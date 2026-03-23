#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <unordered_map>
#include <string>
#include <mutex>

class BehaviorRouterNode : public rclcpp::Node
{
public:
  BehaviorRouterNode() : Node("behavior_router_node")
  {
    current_zone_ = "UNKNOWN";

    zone_sub_ = create_subscription<std_msgs::msg::String>(
      "/current_zone", 10, std::bind(&BehaviorRouterNode::onZone, this, std::placeholders::_1));

    task_sub_ = create_subscription<std_msgs::msg::String>(
      "/task_signal", 10, std::bind(&BehaviorRouterNode::onTaskSignal, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "behavior_router_node started.");
  }

private:
  void onZone(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    current_zone_ = msg->data;
    RCLCPP_INFO(get_logger(), "Current zone updated: %s", current_zone_.c_str());
  }

  void onTaskSignal(const std_msgs::msg::String::SharedPtr msg)
  {
    std::string zone;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      zone = current_zone_;
    }
    const std::string signal = msg->data;
    const std::string action = resolveAction(signal, zone);

    RCLCPP_INFO(get_logger(), "[ROUTER] signal=%s, zone=%s => %s",
      signal.c_str(), zone.c_str(), action.c_str());
  }

  std::string resolveAction(const std::string &signal, const std::string &zone)
  {
    if (signal == "PICK") {
      if (zone == "ZONE_A") return "action_A_pick";
      if (zone == "ZONE_B") return "action_B_pick";
      return "action_unknown_pick";
    } else if (signal == "PLACE") {
      if (zone == "ZONE_A") return "action_A_place";
      if (zone == "ZONE_B") return "action_B_place";
      return "action_unknown_place";
    }
    return "action_no_rule";
  }

private:
  std::mutex mtx_;
  std::string current_zone_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zone_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorRouterNode>());
  rclcpp::shutdown();
  return 0;
}