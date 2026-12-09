#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "robomini_interfaces/msg/gimbal_to_vision.hpp"
#include "robomini_interfaces/msg/vision_to_gimbal.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"

#include "robomini_sim/json_codec.hpp"

class LauncherNode : public rclcpp::Node
{
public:
  LauncherNode()
  : Node("launcher_node")
  {
    side_ = declare_parameter<std::string>("side", "blue");
    if (side_ != "blue" && side_ != "red") {
      throw std::runtime_error("side must be blue or red");
    }
    default_speed_ = declare_parameter<double>("default_speed", 12.0);
    fire_rate_ = std::max(0.1, declare_parameter<double>("fire_rate", 3.0));
    clamp_to_limits_ = declare_parameter<bool>("clamp_to_limits", true);
    yaw_limit_ = deg_to_rad(declare_parameter<double>("yaw_limit_deg", 90.0));
    pitch_min_ = deg_to_rad(declare_parameter<double>("pitch_min_deg", -10.0));
    pitch_max_ = deg_to_rad(declare_parameter<double>("pitch_max_deg", 45.0));
    control_timeout_ = std::max(
      0.05, declare_parameter<double>("control_timeout", 1.0));
    const double g2v_rate = std::max(
      1.0, declare_parameter<double>("gimbal_to_vision_rate", 100.0));

    gimbal_pub_ = create_publisher<std_msgs::msg::String>(
      "/launcher/" + side_ + "/gimbal", 10);
    fire_pub_ = create_publisher<std_msgs::msg::String>(
      "/launcher/" + side_ + "/fire", 10);
    to_vision_pub_ = create_publisher<robomini_interfaces::msg::GimbalToVision>(
      "/gimbal_to_vision", 10);
    state_sub_ = create_subscription<std_msgs::msg::String>(
      "/launcher/" + side_ + "/state", 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {on_gz_state(msg->data);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/sim/launcher_imu", 50,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
        const double norm = std::sqrt(
          msg->orientation.w * msg->orientation.w +
          msg->orientation.x * msg->orientation.x +
          msg->orientation.y * msg->orientation.y +
          msg->orientation.z * msg->orientation.z);
        if (norm > 1e-9) {
          imu_q_ = {msg->orientation.w / norm, msg->orientation.x / norm,
            msg->orientation.y / norm, msg->orientation.z / norm};
          imu_time_ = now_seconds();
        }
      });
    vision_sub_ = create_subscription<robomini_interfaces::msg::VisionToGimbal>(
      "/vision_to_gimbal", 10,
      [this](robomini_interfaces::msg::VisionToGimbal::ConstSharedPtr msg) {
        on_vision(*msg);
      });
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / g2v_rate),
      [this]() {publish_gimbal_to_vision();});

    RCLCPP_INFO(
      get_logger(), "launcher_node started: side=%s speed=%.2f fire_rate=%.1f",
      side_.c_str(), default_speed_, fire_rate_);
  }

private:
  static double deg_to_rad(double value) {return value * M_PI / 180.0;}
  double now_seconds() const
  {
    return static_cast<double>(now().nanoseconds()) * 1e-9;
  }

  void on_vision(const robomini_interfaces::msg::VisionToGimbal & msg)
  {
    if (msg.mode > 2) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "ignoring invalid vision mode %u", msg.mode);
      return;
    }
    if (msg.mode == 0) {
      return;
    }
    double yaw = msg.yaw;
    const double pitch = msg.pitch;
    for (const double value : {
        yaw, pitch, msg.yaw_vel, msg.yaw_acc, msg.pitch_vel, msg.pitch_acc})
    {
      if (!std::isfinite(value)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "ignoring non-finite gimbal command");
        return;
      }
    }
    if (clamp_to_limits_) {
      yaw = std::max(-yaw_limit_, std::min(yaw_limit_, yaw));
      const double clamped_pitch = std::max(pitch_min_, std::min(pitch_max_, pitch));
      try {
        publish_gimbal_command(
          yaw, clamped_pitch, msg.yaw_vel, msg.yaw_acc,
          msg.pitch_vel, msg.pitch_acc);
      } catch (const std::exception & exc) {
        RCLCPP_WARN(get_logger(), "gimbal JSON encoding failed: %s", exc.what());
        return;
      }
    } else {
      try {
        publish_gimbal_command(
          yaw, pitch, msg.yaw_vel, msg.yaw_acc,
          msg.pitch_vel, msg.pitch_acc);
      } catch (const std::exception & exc) {
        RCLCPP_WARN(get_logger(), "gimbal JSON encoding failed: %s", exc.what());
        return;
      }
    }
    last_control_time_ = now_seconds();
    if (msg.mode == 2) {
      fire();
    }
  }

  void publish_gimbal_command(
    double yaw, double pitch,
    double yaw_vel, double yaw_acc,
    double pitch_vel, double pitch_acc)
  {
    std_msgs::msg::String message;
    message.data = robomini_sim::encode_gimbal(
      yaw, pitch, yaw_vel, yaw_acc, pitch_vel, pitch_acc);
    gimbal_pub_->publish(message);
  }

  void fire()
  {
    const double now_s = now_seconds();
    if (last_fire_time_ && now_s - *last_fire_time_ < 1.0 / fire_rate_) {
      return;
    }
    last_fire_time_ = now_s;
    std_msgs::msg::String message;
    message.data = robomini_sim::encode_fire(default_speed_);
    fire_pub_->publish(message);
    ++fire_requests_;
    RCLCPP_INFO(
      get_logger(), "fire command #%zu speed=%.2f", fire_requests_, default_speed_);
  }

  void on_gz_state(const std::string & payload)
  {
    try {
      state_ = robomini_sim::decode_gimbal_state(payload);
    } catch (const std::exception & exc) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "cannot decode launcher state: %s", exc.what());
    }
  }

  void publish_gimbal_to_vision()
  {
    if (!state_) {
      return;
    }
    const double now_s = now_seconds();
    robomini_interfaces::msg::GimbalToVision message;
    message.mode = now_s - last_control_time_ <= control_timeout_ ? 1 : 0;
    if (imu_q_ && now_s - imu_time_ <= 0.5) {
      message.q = *imu_q_;
    } else {
      const double c1 = std::cos(0.5 * state_->yaw);
      const double s1 = std::sin(0.5 * state_->yaw);
      const double c2 = std::cos(0.5 * state_->pitch);
      const double s2 = std::sin(0.5 * state_->pitch);
      message.q = {c1 * c2, c1 * s2, s1 * s2, s1 * c2};
    }
    message.yaw = state_->yaw;
    message.yaw_vel = state_->yaw_vel;
    message.pitch = state_->pitch;
    message.pitch_vel = state_->pitch_vel;
    message.bullet_speed = default_speed_;
    message.bullet_count = static_cast<std::uint16_t>(state_->balls_fired & 0xFFFF);
    to_vision_pub_->publish(message);
  }

  std::string side_;
  double default_speed_{12.0};
  double fire_rate_{3.0};
  bool clamp_to_limits_{true};
  double yaw_limit_{};
  double pitch_min_{};
  double pitch_max_{};
  double control_timeout_{1.0};
  double last_control_time_{-1e9};
  std::optional<double> last_fire_time_;
  std::size_t fire_requests_{};
  std::optional<robomini_sim::GimbalStateEvent> state_;
  std::optional<std::array<double, 4>> imu_q_;
  double imu_time_{-1e9};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr gimbal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fire_pub_;
  rclcpp::Publisher<robomini_interfaces::msg::GimbalToVision>::SharedPtr to_vision_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::VisionToGimbal>::SharedPtr vision_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LauncherNode>());
  rclcpp::shutdown();
  return 0;
}
