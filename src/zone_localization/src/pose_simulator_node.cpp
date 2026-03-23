#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <opencv2/opencv.hpp>
#include <mutex>
#include <string>
#include <cmath>

class PoseSimulatorNode : public rclcpp::Node
{
public:
  PoseSimulatorNode() : Node("pose_simulator_node")
  {
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    topic_name_ = declare_parameter<std::string>("topic_name", "/fake_pose");
    map_width_m_ = declare_parameter<double>("map_width_m", 5.2);
    map_height_m_ = declare_parameter<double>("map_height_m", 1.6);
    pixels_per_meter_ = declare_parameter<double>("pixels_per_meter", 200.0);
    step_m_ = declare_parameter<double>("step_m", 0.05);
    yaw_step_deg_ = declare_parameter<double>("yaw_step_deg", 5.0);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 20.0);
    window_name_ = declare_parameter<std::string>("window_name", "Pose Simulator (WASD/Arrows, Q/E yaw, click to set)");
    init_x_ = declare_parameter<double>("init_x", 1.0);
    init_y_ = declare_parameter<double>("init_y", 0.8);
    init_yaw_deg_ = declare_parameter<double>("init_yaw_deg", 0.0);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(topic_name_, 10);

    x_ = init_x_;
    y_ = init_y_;
    yaw_rad_ = init_yaw_deg_ * M_PI / 180.0;

    img_w_ = static_cast<int>(std::round(map_width_m_ * pixels_per_meter_));
    img_h_ = static_cast<int>(std::round(map_height_m_ * pixels_per_meter_));

    cv::namedWindow(window_name_, cv::WINDOW_AUTOSIZE);
    cv::setMouseCallback(window_name_, &PoseSimulatorNode::onMouseThunk, this);

    auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_hz_));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&PoseSimulatorNode::onTimer, this));

    RCLCPP_INFO(get_logger(),
      "pose_simulator_node started. Publish %s in frame %s", topic_name_.c_str(), frame_id_.c_str());
    RCLCPP_INFO(get_logger(),
      "Controls: W/A/S/D or Arrow keys, Q/E yaw, mouse left click set position, R reset yaw");
  }

  ~PoseSimulatorNode() override
  {
    cv::destroyWindow(window_name_);
  }

private:
  static void onMouseThunk(int event, int x, int y, int flags, void* userdata)
  {
    (void)flags;
    auto* self = static_cast<PoseSimulatorNode*>(userdata);
    self->onMouse(event, x, y);
  }

  void onMouse(int event, int px, int py)
  {
    if (event != cv::EVENT_LBUTTONDOWN) return;
    std::lock_guard<std::mutex> lk(mtx_);
    x_ = px / pixels_per_meter_;
    y_ = (img_h_ - py) / pixels_per_meter_;
    clampPose();
  }

  void clampPose()
  {
    x_ = std::max(0.0, std::min(map_width_m_, x_));
    y_ = std::max(0.0, std::min(map_height_m_, y_));
    while (yaw_rad_ > M_PI) yaw_rad_ -= 2.0 * M_PI;
    while (yaw_rad_ < -M_PI) yaw_rad_ += 2.0 * M_PI;
  }

  void handleKey(int key)
  {
    std::lock_guard<std::mutex> lk(mtx_);

    // WASD
    if (key == 'w' || key == 'W') y_ += step_m_;
    else if (key == 's' || key == 'S') y_ -= step_m_;
    else if (key == 'a' || key == 'A') x_ -= step_m_;
    else if (key == 'd' || key == 'D') x_ += step_m_;
    // Q/E yaw
    else if (key == 'q' || key == 'Q') yaw_rad_ += yaw_step_deg_ * M_PI / 180.0;
    else if (key == 'e' || key == 'E') yaw_rad_ -= yaw_step_deg_ * M_PI / 180.0;
    else if (key == 'r' || key == 'R') yaw_rad_ = 0.0;
    // Arrows (OpenCV keycodes common values)
    else if (key == 82 || key == 2490368) y_ += step_m_; // up
    else if (key == 84 || key == 2621440) y_ -= step_m_; // down
    else if (key == 81 || key == 2424832) x_ -= step_m_; // left
    else if (key == 83 || key == 2555904) x_ += step_m_; // right

    clampPose();
  }

  void publishPose()
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.pose.position.x = x_;
    msg.pose.position.y = y_;
    msg.pose.position.z = 0.0;
    msg.pose.orientation.x = 0.0;
    msg.pose.orientation.y = 0.0;
    msg.pose.orientation.z = std::sin(yaw_rad_ * 0.5);
    msg.pose.orientation.w = std::cos(yaw_rad_ * 0.5);
    pose_pub_->publish(msg);
  }

  void drawUi()
  {
    cv::Mat canvas(img_h_, img_w_, CV_8UC3, cv::Scalar(35, 35, 35));

    // grid
    const int grid = static_cast<int>(pixels_per_meter_ * 0.2); // 20cm
    for (int x = 0; x < img_w_; x += std::max(1, grid)) {
      cv::line(canvas, cv::Point(x, 0), cv::Point(x, img_h_ - 1), cv::Scalar(60, 60, 60), 1);
    }
    for (int y = 0; y < img_h_; y += std::max(1, grid)) {
      cv::line(canvas, cv::Point(0, y), cv::Point(img_w_ - 1, y), cv::Scalar(60, 60, 60), 1);
    }

    // robot marker
    int px = static_cast<int>(std::round(x_ * pixels_per_meter_));
    int py = img_h_ - static_cast<int>(std::round(y_ * pixels_per_meter_));
    cv::circle(canvas, cv::Point(px, py), 7, cv::Scalar(0, 255, 255), -1);

    int hx = px + static_cast<int>(std::round(25.0 * std::cos(yaw_rad_)));
    int hy = py - static_cast<int>(std::round(25.0 * std::sin(yaw_rad_)));
    cv::arrowedLine(canvas, cv::Point(px, py), cv::Point(hx, hy), cv::Scalar(0, 255, 255), 2);

    std::string txt1 = "x=" + std::to_string(x_).substr(0,5) +
                       " y=" + std::to_string(y_).substr(0,5) +
                       " yaw_deg=" + std::to_string(yaw_rad_ * 180.0 / M_PI).substr(0,6);
    cv::putText(canvas, txt1, cv::Point(10, 24), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(220,220,220), 1);
    cv::putText(canvas, "WASD/Arrows move, Q/E yaw, click set pos",
                cv::Point(10, 48), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(200,200,200), 1);

    cv::imshow(window_name_, canvas);
  }

  void onTimer()
  {
    drawUi();
    int key = cv::waitKey(1);
    if (key > 0) handleKey(key);
    publishPose();
  }

private:
  std::string frame_id_;
  std::string topic_name_;
  double map_width_m_, map_height_m_, pixels_per_meter_;
  double step_m_, yaw_step_deg_, publish_rate_hz_;
  std::string window_name_;
  double init_x_, init_y_, init_yaw_deg_;

  int img_w_{800}, img_h_{300};

  std::mutex mtx_;
  double x_{0.0}, y_{0.0}, yaw_rad_{0.0};

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseSimulatorNode>());
  rclcpp::shutdown();
  return 0;
}