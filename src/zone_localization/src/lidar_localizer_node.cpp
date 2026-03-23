#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>
#include <string>
#include <limits>
#include <fstream>
#include <sstream>
#include <algorithm>
#include <mutex>

struct MapData {
  int width{0}, height{0};
  double resolution{0.05};
  double origin_x{0.0}, origin_y{0.0};
  std::vector<uint8_t> occ;      // 0 free, 100 occupied
  std::vector<float> dist_field; // meter distance to nearest obstacle
};

class LidarLocalizerNode : public rclcpp::Node {
public:
  LidarLocalizerNode() : Node("lidar_localizer_node")
  {
    map_yaml_ = declare_parameter<std::string>("map_yaml", "");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");

    init_x_ = declare_parameter<double>("init_x", 0.6);
    init_y_ = declare_parameter<double>("init_y", 0.8);
    init_yaw_ = declare_parameter<double>("init_yaw", 0.0);

    search_dx_ = declare_parameter<double>("search_dx", 0.05);
    search_dy_ = declare_parameter<double>("search_dy", 0.05);
    search_dyaw_ = declare_parameter<double>("search_dyaw", 0.05);
    search_nx_ = declare_parameter<int>("search_nx", 5);
    search_ny_ = declare_parameter<int>("search_ny", 5);
    search_nyaw_ = declare_parameter<int>("search_nyaw", 5);

    max_range_ = declare_parameter<double>("max_range", 8.0);
    score_reject_th_ = declare_parameter<double>("score_reject_th", 0.35);
    publish_tf_ = declare_parameter<bool>("publish_tf", true);

    if (map_yaml_.empty()) {
      RCLCPP_FATAL(get_logger(), "map_yaml is empty.");
      throw std::runtime_error("map_yaml empty");
    }
    if (!loadMapFromYaml(map_yaml_, map_)) {
      RCLCPP_FATAL(get_logger(), "Failed to load map yaml: %s", map_yaml_.c_str());
      throw std::runtime_error("map load failed");
    }
    buildDistanceField(map_);

    pose_x_ = init_x_;
    pose_y_ = init_y_;
    pose_yaw_ = init_yaw_;

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LidarLocalizerNode::onScan, this, std::placeholders::_1));

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/localized_pose", 10);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    RCLCPP_INFO(get_logger(), "lidar_localizer_node ready. map=%s", map_yaml_.c_str());
  }

private:
  static bool readPGM(const std::string &path, int &w, int &h, std::vector<uint8_t> &img) {
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) return false;
    std::string magic;
    f >> magic;
    if (magic != "P5") return false;
    f >> w >> h;
    int maxv;
    f >> maxv;
    f.get(); // newline
    img.resize(w * h);
    f.read(reinterpret_cast<char*>(img.data()), img.size());
    return static_cast<int>(f.gcount()) == w * h;
  }

  bool loadMapFromYaml(const std::string &yaml_path, MapData &m) {
    YAML::Node y = YAML::LoadFile(yaml_path);
    std::string image = y["image"].as<std::string>();
    m.resolution = y["resolution"].as<double>();
    auto origin = y["origin"];
    m.origin_x = origin[0].as<double>();
    m.origin_y = origin[1].as<double>();
    double occ_th = y["occupied_thresh"] ? y["occupied_thresh"].as<double>() : 0.65;
    int negate = y["negate"] ? y["negate"].as<int>() : 0;

    std::string dir = yaml_path.substr(0, yaml_path.find_last_of("/\\"));
    std::string pgm = (image.size() && image[0] == '/') ? image : (dir + "/" + image);

    int w=0,h=0;
    std::vector<uint8_t> raw;
    if (!readPGM(pgm, w, h, raw)) return false;

    m.width = w; m.height = h;
    m.occ.assign(w*h, 0);

    for (int ypix=0; ypix<h; ++ypix) {
      for (int xpix=0; xpix<w; ++xpix) {
        int idx_img = ypix*w + xpix;
        int y_map = h - 1 - ypix; // flip
        int idx_map = y_map*w + xpix;

        uint8_t v = raw[idx_img];
        float occ_prob = negate ? (v / 255.0f) : ((255.0f - v) / 255.0f);
        m.occ[idx_map] = (occ_prob >= occ_th) ? 100 : 0;
      }
    }
    return true;
  }

  void buildDistanceField(MapData &m) {
    const int n = m.width * m.height;
    m.dist_field.assign(n, 1e6f);

    std::vector<int> obs_idx;
    obs_idx.reserve(n/10);
    for (int i=0;i<n;++i) if (m.occ[i] >= 100) obs_idx.push_back(i);

    for (int y=0;y<m.height;++y) {
      for (int x=0;x<m.width;++x) {
        int idx = y*m.width + x;
        if (m.occ[idx] >= 100) { m.dist_field[idx]=0.0f; continue; }

        float best = 1e6f;
        for (int oi : obs_idx) {
          int ox = oi % m.width;
          int oy = oi / m.width;
          float d = std::hypot(float(x-ox), float(y-oy));
          if (d < best) best = d;
          if (best < 1.5f) break;
        }
        m.dist_field[idx] = best * m.resolution;
      }
    }
  }

  inline bool worldToMap(double wx, double wy, int &mx, int &my) const {
    mx = int(std::floor((wx - map_.origin_x) / map_.resolution));
    my = int(std::floor((wy - map_.origin_y) / map_.resolution));
    return mx >= 0 && mx < map_.width && my >= 0 && my < map_.height;
  }

  float scorePose(const sensor_msgs::msg::LaserScan &scan, double x, double y, double yaw) {
    float score = 0.0f;
    int cnt = 0;

    for (size_t i=0;i<scan.ranges.size();i+=2) { // 降采样
      float r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > std::min(scan.range_max, float(max_range_))) continue;
      double ang = scan.angle_min + i * scan.angle_increment + yaw;
      double wx = x + r * std::cos(ang);
      double wy = y + r * std::sin(ang);

      int mx,my;
      if (!worldToMap(wx, wy, mx, my)) {
        score += 1.0f; // 出图惩罚
        cnt++;
        continue;
      }
      int idx = my * map_.width + mx;
      score += std::min(map_.dist_field[idx], 1.0f);
      cnt++;
    }

    if (cnt == 0) return std::numeric_limits<float>::max();
    return score / cnt; // 越小越好
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    std::lock_guard<std::mutex> lk(mtx_);

    double best_x = pose_x_, best_y = pose_y_, best_yaw = pose_yaw_;
    float best_score = scorePose(*msg, best_x, best_y, best_yaw);

    for (int ix=-search_nx_; ix<=search_nx_; ++ix) {
      for (int iy=-search_ny_; iy<=search_ny_; ++iy) {
        for (int it=-search_nyaw_; it<=search_nyaw_; ++it) {
          double tx = pose_x_ + ix * search_dx_;
          double ty = pose_y_ + iy * search_dy_;
          double tyaw = pose_yaw_ + it * search_dyaw_;
          float s = scorePose(*msg, tx, ty, tyaw);
          if (s < best_score) {
            best_score = s;
            best_x = tx; best_y = ty; best_yaw = tyaw;
          }
        }
      }
    }

    if (best_score < score_reject_th_) {
      pose_x_ = best_x; pose_y_ = best_y; pose_yaw_ = best_yaw;
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Localization score too high: %.3f (pose not updated)", best_score);
    }

    publishPose(msg->header.stamp, pose_x_, pose_y_, pose_yaw_);
  }

  void publishPose(const rclcpp::Time &stamp, double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped p;
    p.header.stamp = stamp;
    p.header.frame_id = map_frame_;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.position.z = 0.0;
    p.pose.orientation.z = std::sin(yaw * 0.5);
    p.pose.orientation.w = std::cos(yaw * 0.5);
    pose_pub_->publish(p);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = stamp;
      t.header.frame_id = map_frame_;
      t.child_frame_id = base_frame_;
      t.transform.translation.x = x;
      t.transform.translation.y = y;
      t.transform.translation.z = 0.0;
      t.transform.rotation = p.pose.orientation;
      tf_broadcaster_->sendTransform(t);
    }
  }

private:
  MapData map_;
  std::mutex mtx_;

  std::string map_yaml_, scan_topic_, base_frame_, map_frame_;
  double init_x_, init_y_, init_yaw_;
  double search_dx_, search_dy_, search_dyaw_;
  int search_nx_, search_ny_, search_nyaw_;
  double max_range_, score_reject_th_;
  bool publish_tf_;

  double pose_x_, pose_y_, pose_yaw_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarLocalizerNode>());
  rclcpp::shutdown();
  return 0;
}