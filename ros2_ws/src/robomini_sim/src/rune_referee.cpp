#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robomini_interfaces/msg/gimbal_to_vision.hpp"
#include "robomini_interfaces/msg/rune_hit.hpp"
#include "robomini_interfaces/msg/rune_state.hpp"
#include "robomini_interfaces/msg/score_board.hpp"
#include "robomini_interfaces/srv/set_rune_mode.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "robomini_sim/json_codec.hpp"
#include "robomini_sim/rune_state_machine.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

std::array<double, 5> base_angles(const std::string & side)
{
  static const std::array<double, 5> blue{
    -121.504, -49.504, 22.496, 94.496, 166.496};
  static const std::array<double, 5> red{
    -157.504, -85.504, -13.504, 58.496, 130.496};
  const auto & degrees = side == "blue" ? blue : red;
  std::array<double, 5> radians{};
  for (std::size_t i = 0; i < degrees.size(); ++i) {
    radians[i] = degrees[i] * kPi / 180.0;
  }
  return radians;
}

builtin_interfaces::msg::Time to_time(double seconds)
{
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(std::floor(seconds));
  result.nanosec = static_cast<std::uint32_t>(
    std::llround((seconds - result.sec) * 1e9));
  if (result.nanosec >= 1000000000u) {
    ++result.sec;
    result.nanosec -= 1000000000u;
  }
  return result;
}
}  // namespace

class RuneReferee : public rclcpp::Node
{
public:
  RuneReferee()
  : Node("rune_referee")
  {
    side_ = declare_parameter<std::string>("side", "blue");
    if (side_ != "blue" && side_ != "red") {
      throw std::runtime_error("side must be blue or red");
    }
    world_name_ = declare_parameter<std::string>("world_name", "robomini");
    reset_world_ = declare_parameter<bool>("reset_world", true);
    refresh_period_ = declare_parameter<double>("refresh_period", 1.0);
    refresh_window_ = declare_parameter<double>("refresh_window", 5.0);
    const double state_rate = std::max(
      1.0, declare_parameter<double>("state_rate", 20.0));
    const double big_a = declare_parameter<double>("big_a", 0.0);
    const double big_omega = declare_parameter<double>("big_omega", 0.0);

    state_machine_ = std::make_unique<robomini_sim::RuneStateMachine>(
      base_angles(side_),
      declare_parameter<std::string>("control_mode", "auto"),
      declare_parameter<std::string>("ammo_mode", "unlimited"),
      static_cast<int>(declare_parameter<std::int64_t>("ammo_quota", 10)),
      declare_parameter<bool>("auto_advance", true),
      declare_parameter<double>("switch_interval", 3.0),
      big_a > 0.0 ? std::optional<double>(big_a) : std::nullopt,
      big_omega > 0.0 ? std::optional<double>(big_omega) : std::nullopt);

    state_pub_ = create_publisher<robomini_interfaces::msg::RuneState>(
      "/rune/state", 10);
    hit_pub_ = create_publisher<robomini_interfaces::msg::RuneHit>(
      "/rune/hit", 10);
    score_pub_ = create_publisher<robomini_interfaces::msg::ScoreBoard>(
      "/score", 10);
    mode_pub_ = create_publisher<std_msgs::msg::String>(
      "/rune/" + side_ + "/mode", 10);
    lights_pub_ = create_publisher<std_msgs::msg::String>(
      "/rune/" + side_ + "/lights", 10);

    hit_sub_ = create_subscription<std_msgs::msg::String>(
      "/rune/" + side_ + "/hit", 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {on_gz_hit(msg->data);});
    rune_state_sub_ = create_subscription<std_msgs::msg::String>(
      "/rune/" + side_ + "/state", 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try {
          const auto state = robomini_sim::decode_rune_state(msg->data);
          state_machine_->hub_angle = state.hub_angle;
          state_machine_->speed = state.speed;
        } catch (const std::exception & exc) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "cannot decode rune state: %s", exc.what());
        }
      });
    gimbal_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
      "/gimbal_to_vision", 10,
      [this](robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg) {
        const int count = msg->bullet_count;
        if (!last_bullet_count_) {
          last_bullet_count_ = count;
          return;
        }
        if (count < *last_bullet_count_) {
          last_bullet_count_ = count;
          return;
        }
        const int delta = count - *last_bullet_count_;
        last_bullet_count_ = count;
        for (int i = 0; i < delta; ++i) {
          state_machine_->on_shot(sim_now());
        }
        if (delta > 0) {
          publish_score();
        }
      });

    set_mode_srv_ = create_service<robomini_interfaces::srv::SetRuneMode>(
      "/rune/set_mode",
      [this](
        const std::shared_ptr<robomini_interfaces::srv::SetRuneMode::Request> request,
        std::shared_ptr<robomini_interfaces::srv::SetRuneMode::Response> response)
      {set_mode(request, response);});
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/rune/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {reset(response, false);});
    next_stage_srv_ = create_service<std_srvs::srv::Trigger>(
      "/rune/next_stage",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {next_stage(response);});
    sim_reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/sim/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {reset(response, true);});
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / state_rate),
      [this]() {on_timer();});

    broadcast_until_ = sim_now() + refresh_window_;
    sync_outputs(true);
    publish_state();
    publish_score();
    RCLCPP_INFO(
      get_logger(), "rune_referee started: side=%s control=%s ammo=%s quota=%d",
      side_.c_str(), state_machine_->control_mode.c_str(),
      state_machine_->ammo_mode.c_str(), state_machine_->ammo_quota);
  }

private:
  double sim_now() const
  {
    return static_cast<double>(now().nanoseconds()) * 1e-9;
  }

  std::array<double, 5> target_angles() const
  {
    const auto base = base_angles(side_);
    std::array<double, 5> result{};
    for (std::size_t i = 0; i < result.size(); ++i) {
      const double value = base[i] - state_machine_->hub_angle;
      result[i] = std::atan2(std::sin(value), std::cos(value));
    }
    return result;
  }

  void sync_outputs(bool force)
  {
    const std::string mode_payload = robomini_sim::encode_mode(
      state_machine_->mode,
      state_machine_->mode == robomini_sim::kBig ? state_machine_->a : std::nullopt,
      state_machine_->mode == robomini_sim::kBig ? state_machine_->omega : std::nullopt,
      state_machine_->mode_started_at);
    const std::string lights_payload = robomini_sim::encode_lights(
      state_machine_->target_states);
    bool changed = false;
    if (force || mode_payload != last_mode_payload_) {
      std_msgs::msg::String msg;
      msg.data = mode_payload;
      mode_pub_->publish(msg);
      last_mode_payload_ = mode_payload;
      changed = true;
      RCLCPP_INFO(
        get_logger(), "mode command: %s", state_machine_->mode.c_str());
    }
    if (force || lights_payload != last_lights_payload_) {
      std_msgs::msg::String msg;
      msg.data = lights_payload;
      lights_pub_->publish(msg);
      last_lights_payload_ = lights_payload;
      changed = true;
    }
    if (changed) {
      broadcast_until_ = std::max(broadcast_until_, sim_now() + refresh_window_);
    }
  }

  void publish_state()
  {
    robomini_interfaces::msg::RuneState msg;
    msg.mode = state_machine_->mode;
    msg.stage = state_machine_->mode == robomini_sim::kFixed ? 0 :
      state_machine_->mode == robomini_sim::kRandomFixed ? 1 :
      state_machine_->mode == robomini_sim::kSmall ? 2 : 3;
    msg.round = state_machine_->round;
    msg.hub_angle = state_machine_->hub_angle;
    msg.speed = state_machine_->speed;
    msg.target_angles = target_angles();
    for (std::size_t i = 0; i < msg.target_states.size(); ++i) {
      msg.target_states[i] = static_cast<std::uint8_t>(state_machine_->target_states[i]);
      msg.targets[i] = robomini_sim::target_state_name(state_machine_->target_states[i]);
    }
    msg.score = state_machine_->points - state_machine_->penalty;
    msg.control_mode = state_machine_->control_mode;
    msg.stamp = this->now();
    state_pub_->publish(msg);
  }

  void publish_score()
  {
    robomini_interfaces::msg::ScoreBoard msg;
    msg.total = state_machine_->points - state_machine_->penalty;
    msg.mode_hits = state_machine_->mode_hits;
    msg.penalty = state_machine_->penalty;
    msg.balls_fired = state_machine_->balls_fired;
    score_pub_->publish(msg);
  }

  void on_timer()
  {
    const double now_s = sim_now();
    const auto tick = state_machine_->tick(now_s);
    if (tick.switched) {
      RCLCPP_INFO(
        get_logger(), "3 s target switch: %d -> %d",
        tick.old_pending.value_or(-1), tick.new_pending.value_or(-1));
    }
    const bool force = now_s < last_broadcast_ ||
      (now_s < broadcast_until_ && now_s - last_broadcast_ >= refresh_period_);
    sync_outputs(force);
    publish_state();
    publish_score();
    if (force) {
      last_broadcast_ = now_s;
    }
  }

  void on_gz_hit(const std::string & payload)
  {
    robomini_sim::RuneHitEvent event;
    try {
      event = robomini_sim::decode_hit(payload);
    } catch (const std::exception & exc) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "cannot decode hit: %s", exc.what());
      return;
    }
    const auto result = state_machine_->on_hit(event.target, sim_now());
    robomini_interfaces::msg::RuneHit msg;
    msg.target = result.target;
    msg.valid = result.valid;
    msg.score = result.score;
    msg.was_pending = result.was_pending;
    msg.ball = event.ball;
    msg.speed = event.speed;
    msg.stamp = to_time(event.stamp > 0.0 ? event.stamp : sim_now());
    hit_pub_->publish(msg);
    if (result.valid) {
      RCLCPP_INFO(
        get_logger(), "valid hit target=%d score=+%d total=%d",
        result.target, result.score, state_machine_->points);
    } else {
      RCLCPP_INFO(
        get_logger(), "invalid hit target=%d reason=%s",
        result.target, result.reason.c_str());
    }
    sync_outputs(false);
    publish_state();
    publish_score();
  }

  void set_mode(
    const std::shared_ptr<robomini_interfaces::srv::SetRuneMode::Request> request,
    std::shared_ptr<robomini_interfaces::srv::SetRuneMode::Response> response)
  {
    try {
      const auto result = state_machine_->set_mode(
        request->mode,
        request->a > 0.0 ? std::optional<double>(request->a) : std::nullopt,
        request->omega > 0.0 ? std::optional<double>(request->omega) : std::nullopt,
        sim_now());
      broadcast_until_ = sim_now() + refresh_window_;
      sync_outputs(true);
      publish_state();
      publish_score();
      response->success = true;
      response->message = "mode=" + result.new_mode + ", round=" +
        std::to_string(result.round);
    } catch (const std::exception & exc) {
      response->success = false;
      response->message = std::string("switch failed: ") + exc.what();
    }
  }

  void reset(
    const std::shared_ptr<std_srvs::srv::Trigger::Response> response,
    bool reset_gazebo)
  {
    state_machine_->reset(sim_now());
    last_bullet_count_ = 0;
    broadcast_until_ = sim_now() + refresh_window_;
    sync_outputs(true);
    publish_state();
    publish_score();
    response->success = true;
    response->message = "referee state reset";
    if (reset_gazebo && reset_world_) {
      std::thread([world = world_name_]() {
          const std::string command =
          "gz service -s /world/" + world +
          "/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean "
          "--timeout 3000 --req 'reset: {all: true}' >/dev/null 2>&1";
          (void)std::system(command.c_str());
        }).detach();
    }
  }

  void next_stage(
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    try {
      const auto result = state_machine_->advance(
        std::nullopt, std::nullopt, std::nullopt, sim_now(), "service");
      broadcast_until_ = sim_now() + refresh_window_;
      sync_outputs(true);
      publish_state();
      publish_score();
      response->success = true;
      response->message = "advanced: mode=" + result.new_mode;
    } catch (const std::exception & exc) {
      response->success = false;
      response->message = exc.what();
    }
  }

  std::string side_;
  std::string world_name_;
  bool reset_world_{true};
  double refresh_period_{1.0};
  double refresh_window_{5.0};
  double broadcast_until_{-1.0};
  double last_broadcast_{-1.0};
  std::optional<int> last_bullet_count_;
  std::string last_mode_payload_;
  std::string last_lights_payload_;
  std::unique_ptr<robomini_sim::RuneStateMachine> state_machine_;

  rclcpp::Publisher<robomini_interfaces::msg::RuneState>::SharedPtr state_pub_;
  rclcpp::Publisher<robomini_interfaces::msg::RuneHit>::SharedPtr hit_pub_;
  rclcpp::Publisher<robomini_interfaces::msg::ScoreBoard>::SharedPtr score_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lights_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr hit_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rune_state_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr gimbal_sub_;
  rclcpp::Service<robomini_interfaces::srv::SetRuneMode>::SharedPtr set_mode_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr next_stage_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr sim_reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RuneReferee>());
  rclcpp::shutdown();
  return 0;
}
