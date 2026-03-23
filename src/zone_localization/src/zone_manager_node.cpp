#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <yaml-cpp/yaml.h>

#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <algorithm>

#include "zone_localization/point_in_polygon.hpp"

using zone_localization::Point2D;

struct ZoneDef
{
  std::string name;
  int priority{0};
  std::vector<Point2D> polygon;
};

class ZoneManagerNode : public rclcpp::Node
{
public:
  ZoneManagerNode() : Node("zone_manager_node")
  {
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("global_frame", "map");
    declare_parameter<bool>("allow_fallback_to_odom", true);
    declare_parameter<bool>("use_tf", true);
    declare_parameter<double>("update_rate", 10.0);
    declare_parameter<double>("debounce_sec", 0.5);
    declare_parameter<double>("hysteresis_m", 0.15);
    declare_parameter<std::string>("zones_file", "");
    declare_parameter<bool>("use_fixed_pose", false);
    declare_parameter<std::vector<double>>("fixed_pose_xy", std::vector<double>{0.0, 0.0});

    get_parameter("base_frame", base_frame_);
    get_parameter("global_frame", global_frame_);
    get_parameter("allow_fallback_to_odom", allow_fallback_to_odom_);
    get_parameter("use_tf", use_tf_);
    get_parameter("update_rate", update_rate_);
    get_parameter("debounce_sec", debounce_sec_);
    get_parameter("hysteresis_m", hysteresis_m_);
    get_parameter("zones_file", zones_file_);
    get_parameter("use_fixed_pose", use_fixed_pose_);
    get_parameter("fixed_pose_xy", fixed_pose_xy_);

    if (zones_file_.empty()) {
      RCLCPP_FATAL(get_logger(), "zones_file is empty, please set it in launch/yaml.");
      throw std::runtime_error("zones_file empty");
    }
    loadZones(zones_file_);

    current_zone_pub_ = create_publisher<std_msgs::msg::String>("/current_zone", 10);
    zone_event_pub_ = create_publisher<std_msgs::msg::String>("/zone_event", 10);

    fake_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/fake_pose", 10, std::bind(&ZoneManagerNode::onFakePose, this, std::placeholders::_1));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto period = std::chrono::duration<double>(1.0 / std::max(1.0, update_rate_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&ZoneManagerNode::onTimer, this));

    RCLCPP_INFO(get_logger(), "zone_manager_node started. use_tf=%d, global_frame=%s, base_frame=%s",
      use_tf_, global_frame_.c_str(), base_frame_.c_str());
  }

private:
  void loadZones(const std::string &path)
  {
    YAML::Node root = YAML::LoadFile(path);
    if (!root["zones"]) {
      throw std::runtime_error("zones.yaml missing 'zones'");
    }
    zones_.clear();
    for (const auto &z : root["zones"]) {
      ZoneDef zone;
      zone.name = z["name"].as<std::string>();
      zone.priority = z["priority"] ? z["priority"].as<int>() : 0;
      for (const auto &pt : z["polygon"]) {
        if (pt.size() != 2) continue;
        zone.polygon.push_back(Point2D{pt[0].as<double>(), pt[1].as<double>()});
      }
      if (zone.polygon.size() >= 3) zones_.push_back(zone);
    }
    std::sort(zones_.begin(), zones_.end(),
      [](const ZoneDef &a, const ZoneDef &b){ return a.priority > b.priority; });
    RCLCPP_INFO(get_logger(), "Loaded %zu zones from %s", zones_.size(), path.c_str());
  }

  void onFakePose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    latest_fake_pose_ = *msg;
  }

  std::optional<Point2D> getPoseXY()
  {
    if (use_fixed_pose_) {
      if (fixed_pose_xy_.size() >= 2) return Point2D{fixed_pose_xy_[0], fixed_pose_xy_[1]};
      return std::nullopt;
    }

    if (use_tf_) {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
        return Point2D{tf.transform.translation.x, tf.transform.translation.y};
      } catch (...) {
        if (allow_fallback_to_odom_ && global_frame_ != "odom") {
          try {
            tf = tf_buffer_->lookupTransform("odom", base_frame_, tf2::TimePointZero);
            return Point2D{tf.transform.translation.x, tf.transform.translation.y};
          } catch (...) {
          }
        }
      }
    }

    std::lock_guard<std::mutex> lk(mtx_);
    if (latest_fake_pose_) {
      return Point2D{latest_fake_pose_->pose.position.x, latest_fake_pose_->pose.position.y};
    }
    return std::nullopt;
  }

  std::string classifyCandidate(const Point2D &p, const std::string &current_zone)
  {
    if (!current_zone.empty() && current_zone != "UNKNOWN") {
      auto it = std::find_if(zones_.begin(), zones_.end(), [&](const ZoneDef &z){ return z.name == current_zone; });
      if (it != zones_.end()) {
        bool inside = zone_localization::pointInPolygon(p, it->polygon);
        if (inside) return current_zone;
        double d = zone_localization::distanceToPolygonBoundary(p, it->polygon);
        if (d <= hysteresis_m_) return current_zone;
      }
    }

    for (const auto &z : zones_) {
      if (zone_localization::pointInPolygon(p, z.polygon)) return z.name;
    }
    return "UNKNOWN";
  }

  void publishZone(const std::string &zone)
  {
    std_msgs::msg::String msg;
    msg.data = zone;
    current_zone_pub_->publish(msg);
  }

  void publishEvent(const std::string &event)
  {
    std_msgs::msg::String msg;
    msg.data = event;
    zone_event_pub_->publish(msg);
  }

  void onTimer()
  {
    auto p = getPoseXY();
    if (!p) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No pose available (tf/fake_pose/fixed_pose).");
      return;
    }

    const std::string candidate = classifyCandidate(*p, stable_zone_);
    const auto now = this->now();

    if (candidate != pending_zone_) {
      pending_zone_ = candidate;
      pending_since_ = now;
    }

    const double held = (now - pending_since_).seconds();
    if (pending_zone_ != stable_zone_ && held >= debounce_sec_) {
      std::string old_zone = stable_zone_;
      stable_zone_ = pending_zone_;
      publishZone(stable_zone_);

      if (!old_zone.empty() && old_zone != "UNKNOWN") publishEvent("EXIT:" + old_zone);
      if (!stable_zone_.empty() && stable_zone_ != "UNKNOWN") publishEvent("ENTER:" + stable_zone_);

      RCLCPP_INFO(get_logger(), "Zone switched: %s -> %s at (%.3f, %.3f)",
        old_zone.c_str(), stable_zone_.c_str(), p->x, p->y);
    }

    RCLCPP_DEBUG(get_logger(), "pose=(%.3f, %.3f), candidate=%s, stable=%s",
      p->x, p->y, candidate.c_str(), stable_zone_.c_str());
  }

private:
  std::string base_frame_;
  std::string global_frame_;
  bool allow_fallback_to_odom_{true};
  bool use_tf_{true};
  double update_rate_{10.0};
  double debounce_sec_{0.5};
  double hysteresis_m_{0.15};
  std::string zones_file_;
  bool use_fixed_pose_{false};
  std::vector<double> fixed_pose_xy_;

  std::vector<ZoneDef> zones_;

  std::mutex mtx_;
  std::optional<geometry_msgs::msg::PoseStamped> latest_fake_pose_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr fake_pose_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr current_zone_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr zone_event_pub_;

  std::string pending_zone_{"UNKNOWN"};
  rclcpp::Time pending_since_{0, 0, RCL_ROS_TIME};
  std::string stable_zone_{"UNKNOWN"};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ZoneManagerNode>());
  rclcpp::shutdown();
  return 0;
}