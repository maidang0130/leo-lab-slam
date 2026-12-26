#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "guard.hpp"

using namespace std::chrono_literals;

class PoseGuard : public rclcpp::Node
{
public:
  PoseGuard()
  : Node("leo_pose_guard"),
    guard_(declare_parameter<std::string>("frame", "slam_world"),
      declare_parameter("max_step_m", 0.10), declare_parameter("timeout_s", 1.0))
  {
    status_ = create_publisher<std_msgs::msg::String>("status", 10);
    input_ = create_subscription<leo::Guard::Pose>(
      "pose", rclcpp::SensorDataQoS(), [this](const leo::Guard::Pose & msg) {
        const auto now = leo::Guard::Clock::now();
        check_timeout(now);
        report(guard_.observe(msg, now));
      });
    timer_ = create_wall_timer(50ms, [this]() {check_timeout(leo::Guard::Clock::now());});
  }

private:
  void check_timeout(leo::Guard::Clock::time_point now)
  {
    if (guard_.check_timeout(now)) {
      report("TIMEOUT");
    }
  }

  void report(const std::string & code)
  {
    std_msgs::msg::String msg;
    msg.data = code;
    status_->publish(msg);
  }

  leo::Guard guard_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<leo::Guard::Pose>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PoseGuard>());
  rclcpp::shutdown();
  return 0;
}
