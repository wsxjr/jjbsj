#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "robomini_interfaces/msg/vision_to_gimbal.hpp"

using namespace std::chrono_literals;

class ContinuousFireNode : public rclcpp::Node
{
public:
  ContinuousFireNode()
  : Node("continuous_fire_node")
  {
    command_topic_ = declare_parameter<std::string>(
      "command_topic", "/vision_to_gimbal");
    const double publish_rate_hz =
      std::max(1.0, declare_parameter<double>("publish_rate_hz", 20.0));

    command_.mode = 2;
    command_.yaw = declare_parameter<double>("yaw", 0.0);
    command_.pitch = declare_parameter<double>("pitch", 0.0);
    command_.yaw_vel = declare_parameter<double>("yaw_vel", 0.0);
    command_.yaw_acc = declare_parameter<double>("yaw_acc", 0.0);
    command_.pitch_vel = declare_parameter<double>("pitch_vel", 0.0);
    command_.pitch_acc = declare_parameter<double>("pitch_acc", 0.0);

    for (const double value : {
        command_.yaw, command_.pitch, command_.yaw_vel,
        command_.yaw_acc, command_.pitch_vel, command_.pitch_acc})
    {
      if (!std::isfinite(value))
      {
        throw std::runtime_error("all continuous_fire_node angle parameters must be finite");
      }
    }

    publisher_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>(
      command_topic_, 10);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate_hz),
      [this]() {publisher_->publish(command_);});

    RCLCPP_WARN(
      get_logger(),
      "continuous fire started: topic=%s mode=2 yaw=%.3f pitch=%.3f rate=%.0fHz",
      command_topic_.c_str(), command_.yaw, command_.pitch, publish_rate_hz);
  }

private:
  std::string command_topic_;
  robomini_interfaces::msg::VisionToGimbal command_;
  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<ContinuousFireNode>());
  }
  catch (const std::exception & exc)
  {
    RCLCPP_FATAL(rclcpp::get_logger("continuous_fire_node"), "%s", exc.what());
  }
  rclcpp::shutdown();
  return 0;
}
