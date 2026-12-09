#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <json/json.h>

#include "rclcpp/rclcpp.hpp"
#include "robomini_interfaces/msg/gimbal_to_vision.hpp"
#include "robomini_interfaces/msg/rune_state.hpp"
#include "robomini_interfaces/msg/target_detection_array.hpp"
#include "robomini_interfaces/msg/vision_to_gimbal.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr int kModeIdle = 0;
constexpr int kModeAim = 1;
constexpr int kModeFire = 2;

constexpr const char * kCalibrating = "CALIBRATING";
constexpr const char * kCentering = "CENTERING";
constexpr const char * kReady = "READY";
constexpr const char * kAiming = "AIMING";
constexpr const char * kFire = "FIRE";
constexpr const char * kReturn = "RETURN";
constexpr const char * kFinished = "FINISHED";

struct Point2
{
  double x{};
  double y{};
};

struct Circle
{
  double x{};
  double y{};
  double radius{};
};
}  // namespace

class TrackerNode : public rclcpp::Node
{
public:
  TrackerNode()
  : Node("target_tracker_node")
  {
    detections_topic_ = declare_parameter<std::string>(
      "detections_topic", "/target_detections");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/camera/camera_info");
    feedback_topic_ = declare_parameter<std::string>(
      "feedback_topic", "/gimbal_to_vision");
    command_topic_ = declare_parameter<std::string>(
      "command_topic", "/vision_to_gimbal");
    state_topic_ = declare_parameter<std::string>("state_topic", "/tracker_state");
    side_ = declare_parameter<std::string>("side", "blue");
    if (side_ != "blue" && side_ != "red") {
      throw std::runtime_error("side must be blue or red");
    }
    rune_state_topic_ = declare_parameter<std::string>(
      "rune_state_topic", "/rune/state");
    const std::string default_mode_topic = "/rune/" + side_ + "/mode";
    std::string configured_mode_topic = declare_parameter<std::string>(
      "rune_mode_topic", "/rune/blue/mode");
    rune_mode_topic_ =
      configured_mode_topic == "/rune/blue/mode" ? default_mode_topic :
      configured_mode_topic;

    const double control_rate = std::max(
      1.0, declare_parameter<double>("control_rate_hz", 50.0));
    target_state_ = declare_parameter<std::string>("target_state", "pending");
    detection_timeout_ = std::max(
      0.0, declare_parameter<double>("detection_timeout_sec", 0.30));
    camera_info_timeout_ = std::max(
      0.0, declare_parameter<double>("camera_info_timeout_sec", 1.0));
    feedback_timeout_ = std::max(
      0.0, declare_parameter<double>("feedback_timeout_sec", 0.25));

    home_yaw_ = deg_to_rad(declare_parameter<double>("home_yaw_deg", 0.0));
    home_pitch_ = deg_to_rad(declare_parameter<double>("home_pitch_deg", 10.0));
    home_tolerance_ = deg_to_rad(std::max(
      0.0, declare_parameter<double>("home_tolerance_deg", 1.0)));
    omega_ = declare_parameter<double>("omega", kPi / 3.0);
    omega_sign_ = declare_parameter<double>("omega_sign", 1.0);
    shot_lead_time_ = std::max(
      0.0, declare_parameter<double>("shot_lead_time_sec", 0.15));
    aim_pitch_offset_ = deg_to_rad(
      declare_parameter<double>("aim_pitch_offset_deg", 6.0));
    max_aim_time_ = std::max(
      0.0, declare_parameter<double>("max_aim_time_sec", 2.0));
    fire_tolerance_ = deg_to_rad(std::max(
      0.0, declare_parameter<double>("fire_tolerance_deg", 0.75)));
    fire_hold_time_ = std::max(
      0.0, declare_parameter<double>("fire_hold_sec", 0.10));
    return_delay_ = std::max(
      0.0, declare_parameter<double>("return_delay_sec", 0.10));
    return_tolerance_ = deg_to_rad(std::max(
      0.0, declare_parameter<double>("return_tolerance_deg", 0.75)));

    calibration_duration_ = std::max(
      0.1, declare_parameter<double>("calibration_duration_sec", 3.0));
    calibration_min_samples_ = std::max(
      3, get_int("calibration_min_samples", 8));
    calibration_ransac_iterations_ = std::max(
      1, get_int("calibration_ransac_iterations", 100));
    calibration_inlier_tolerance_ = std::max(
      0.5, declare_parameter<double>("calibration_inlier_tolerance_px", 8.0));
    min_orbit_radius_ = std::max(
      1.0, declare_parameter<double>("min_orbit_radius_px", 40.0));
    max_orbit_radius_ = std::max(
      min_orbit_radius_,
      declare_parameter<double>("max_orbit_radius_px", 400.0));
    max_orbit_center_offset_ = std::max(
      0.0, declare_parameter<double>("max_orbit_center_offset_px", 300.0));
    switch_jump_ = std::max(
      1.0, declare_parameter<double>("switch_jump_px", 60.0));
    switch_confirm_frames_ = std::max(
      1, get_int("switch_confirm_frames", 3));
    switch_reacquire_timeout_ = std::max(
      0.0, declare_parameter<double>("switch_reacquire_timeout_sec", 1.0));
    final_target_active_count_ = std::max(
      1, get_int("final_target_active_count", 4));
    final_target_confirm_frames_ = std::max(
      1, get_int("final_target_confirm_frames", 3));
    finished_active_count_ = std::max(
      1, get_int("finished_active_count", 5));
    finished_confirm_frames_ = std::max(
      1, get_int("finished_confirm_frames", 3));
    continuous_after_first_shot_ =
      declare_parameter<bool>("continuous_after_first_shot", true);
    yaw_limit_ = deg_to_rad(declare_parameter<double>("yaw_limit_deg", 90.0));
    pitch_min_ = deg_to_rad(declare_parameter<double>("pitch_min_deg", -10.0));
    pitch_max_ = deg_to_rad(declare_parameter<double>("pitch_max_deg", 45.0));
    yaw_error_sign_ = declare_parameter<double>("yaw_error_sign", -1.0);
    pitch_error_sign_ = declare_parameter<double>("pitch_error_sign", 1.0);

    command_pub_ = create_publisher<robomini_interfaces::msg::VisionToGimbal>(
      command_topic_, 10);
    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic_, 10);

    detections_sub_ =
      create_subscription<robomini_interfaces::msg::TargetDetectionArray>(
      detections_topic_, 10,
      [this](robomini_interfaces::msg::TargetDetectionArray::ConstSharedPtr msg) {
        detections_ = *msg;
        detections_time_ = now_seconds();
        ++detection_serial_;
      });
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        if (msg->k.size() >= 6 && std::isfinite(msg->k[0]) &&
        std::isfinite(msg->k[4]) && msg->k[0] > 0.0 && msg->k[4] > 0.0)
        {
          fx_ = msg->k[0];
          fy_ = msg->k[4];
          cx_ = msg->k[2];
          cy_ = msg->k[5];
          camera_info_time_ = now_seconds();
        }
      });
    feedback_sub_ = create_subscription<robomini_interfaces::msg::GimbalToVision>(
      feedback_topic_, 10,
      [this](robomini_interfaces::msg::GimbalToVision::ConstSharedPtr msg) {
        feedback_ = *msg;
        feedback_time_ = now_seconds();
      });
    rune_state_sub_ = create_subscription<robomini_interfaces::msg::RuneState>(
      rune_state_topic_, 10,
      [this](robomini_interfaces::msg::RuneState::ConstSharedPtr msg) {
        if (msg->mode == "fixed" || msg->mode == "random_fixed" ||
        msg->mode == "small" || msg->mode == "big")
        {
          if (motion_mode_ != msg->mode) {
            RCLCPP_INFO(get_logger(), "rune mode changed: %s", msg->mode.c_str());
          }
          motion_mode_ = msg->mode;
        }
        rune_speed_ = msg->speed;
      });
    rune_mode_sub_ = create_subscription<std_msgs::msg::String>(
      rune_mode_topic_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {on_rune_mode(msg->data);});
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / control_rate),
      [this]() {control_loop();});

    RCLCPP_INFO(
      get_logger(),
      "rune tracker started: side=%s home=(%.2f, %.2f)deg omega=%.6f lead=%.3f",
      side_.c_str(), rad_to_deg(home_yaw_), rad_to_deg(home_pitch_),
      omega_, shot_lead_time_);
  }

private:
  static double deg_to_rad(double value) {return value * kPi / 180.0;}
  static double rad_to_deg(double value) {return value * 180.0 / kPi;}
  static double clamp(double value, double low, double high)
  {
    return std::max(low, std::min(high, value));
  }
  static double distance(const Point2 & a, const Point2 & b)
  {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  int get_int(const std::string & name, std::int64_t value)
  {
    return static_cast<int>(declare_parameter<std::int64_t>(name, value));
  }

  double now_seconds() const
  {
    return static_cast<double>(now().nanoseconds()) * 1e-9;
  }

  void control_loop()
  {
    const double now_s = now_seconds();
    publish_state(now_s);
    if (state_ == kFinished || !inputs_ready(now_s)) {
      return;
    }

    const bool new_detection = detection_serial_ != processed_detection_serial_;
    if (new_detection) {
      processed_detection_serial_ = detection_serial_;
      if (all_targets_complete()) {
        ++finished_count_;
      } else {
        finished_count_ = 0;
      }
      if (finished_count_ >= finished_confirm_frames_) {
        finish_all_modes(now_s);
        return;
      }
    }

    const robomini_interfaces::msg::TargetDetection * target = select_target();
    if (state_ == kCalibrating) {
      run_calibration(now_s, new_detection);
    } else if (state_ == kCentering) {
      run_centering(now_s, target);
    } else if (state_ == kReady) {
      run_ready(now_s, target, new_detection);
    } else if (state_ == kAiming) {
      run_aiming(now_s);
    } else if (state_ == kFire) {
      run_fire_hold(now_s);
    } else if (state_ == kReturn) {
      run_return(now_s, target);
    }
  }

  bool inputs_ready(double now_s)
  {
    if (!detections_ || now_s - detections_time_ > detection_timeout_) {
      become_idle("detection result is unavailable or stale");
      return false;
    }
    if (camera_info_time_ < 0.0 || now_s - camera_info_time_ > camera_info_timeout_) {
      become_idle("camera intrinsics are unavailable or stale");
      return false;
    }
    if (!feedback_ || now_s - feedback_time_ > feedback_timeout_) {
      become_idle("gimbal feedback is unavailable or stale");
      return false;
    }
    return true;
  }

  const robomini_interfaces::msg::TargetDetection * select_target() const
  {
    if (!detections_) {
      return nullptr;
    }
    const robomini_interfaces::msg::TargetDetection * best = nullptr;
    double best_dist = std::numeric_limits<double>::infinity();
    for (const auto & target : detections_->detections) {
      if (target.state != target_state_ || target.clipped) {
        continue;
      }
      const double dist =
        std::pow(target.center_x - cx_, 2.0) + std::pow(target.center_y - cy_, 2.0);
      if (dist < best_dist) {
        best_dist = dist;
        best = &target;
      }
    }
    return best;
  }

  int count_state(const std::string & state) const
  {
    int count = 0;
    if (detections_) {
      for (const auto & target : detections_->detections) {
        if (target.state == state) {
          ++count;
        }
      }
    }
    return count;
  }

  bool final_target_ready() const
  {
    int pending = 0;
    if (detections_) {
      for (const auto & target : detections_->detections) {
        if (target.state == "pending" && !target.clipped) {
          ++pending;
        }
      }
    }
    return count_state("active") >= final_target_active_count_ && pending >= 1;
  }

  bool all_targets_complete() const
  {
    return count_state("active") >= finished_active_count_ &&
           count_state("pending") == 0;
  }

  void run_calibration(double now_s, bool new_detection)
  {
    if (calibration_start_ < 0.0) {
      calibration_start_ = now_s;
      calibration_anchor_yaw_ = feedback_->yaw;
      calibration_anchor_pitch_ = feedback_->pitch;
      calibration_samples_.clear();
      RCLCPP_INFO(get_logger(), "automatic centering started: sampling rotating targets");
    }
    publish_aim(calibration_anchor_yaw_, calibration_anchor_pitch_);

    if (new_detection && detections_) {
      for (const auto & target : detections_->detections) {
        if (target.clipped) {
          continue;
        }
        const double radial =
          std::hypot(target.center_x - cx_, target.center_y - cy_);
        if (radial >= min_orbit_radius_ && radial <= max_orbit_radius_) {
          calibration_samples_.push_back({target.center_x, target.center_y});
        }
      }
    }
    const double elapsed = now_s - calibration_start_;
    if (elapsed < calibration_duration_ ||
      static_cast<int>(calibration_samples_.size()) < calibration_min_samples_)
    {
      return;
    }
    if (!finish_calibration()) {
      return;
    }

    centering_yaw_ = clamp(
      calibration_anchor_yaw_ + yaw_error_sign_ * std::atan2(orbit_center_x_ - cx_, fx_),
      -yaw_limit_, yaw_limit_);
    centering_pitch_ = clamp(
      calibration_anchor_pitch_ - pitch_error_sign_ * std::atan2(orbit_center_y_ - cy_, fy_),
      pitch_min_, pitch_max_);
    enter_state(kCentering, now_s);
    RCLCPP_INFO(
      get_logger(), "circle fit: center=(%.1f, %.1f) radius=%.1f samples=%zu",
      orbit_center_x_, orbit_center_y_, orbit_radius_, calibration_samples_.size());
  }

  bool fit_circle(
    const std::vector<Point2> & points,
    Circle & circle) const
  {
    if (points.size() < 3) {
      return false;
    }
    Eigen::MatrixXd a(points.size(), 3);
    Eigen::VectorXd b(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      a(i, 0) = 2.0 * points[i].x;
      a(i, 1) = 2.0 * points[i].y;
      a(i, 2) = 1.0;
      b(i) = points[i].x * points[i].x + points[i].y * points[i].y;
    }
    const Eigen::Vector3d solution = a.colPivHouseholderQr().solve(b);
    if (a.fullPivLu().rank() < 3) {
      return false;
    }
    circle.x = solution[0];
    circle.y = solution[1];
    const double radius_sq = solution[2] + circle.x * circle.x + circle.y * circle.y;
    if (!std::isfinite(radius_sq) || radius_sq <= 0.0) {
      return false;
    }
    circle.radius = std::sqrt(radius_sq);
    return valid_orbit(circle);
  }

  bool valid_orbit(const Circle & circle) const
  {
    if (!std::isfinite(circle.x) || !std::isfinite(circle.y) ||
      !std::isfinite(circle.radius))
    {
      return false;
    }
    if (circle.radius < min_orbit_radius_ || circle.radius > max_orbit_radius_) {
      return false;
    }
    return std::hypot(circle.x - cx_, circle.y - cy_) <= max_orbit_center_offset_;
  }

  bool ransac_circle(Circle & best) const
  {
    if (calibration_samples_.size() < 3) {
      return false;
    }
    std::mt19937 rng(0);
    std::uniform_int_distribution<std::size_t> pick(0, calibration_samples_.size() - 1);
    int best_count = 0;
    std::vector<Point2> best_points;
    for (int iter = 0; iter < calibration_ransac_iterations_; ++iter) {
      std::array<std::size_t, 3> indices{};
      do {
        indices = {pick(rng), pick(rng), pick(rng)};
      } while (indices[0] == indices[1] || indices[0] == indices[2] ||
        indices[1] == indices[2]);
      std::vector<Point2> sample{
        calibration_samples_[indices[0]],
        calibration_samples_[indices[1]],
        calibration_samples_[indices[2]]};
      Circle candidate;
      if (!fit_circle(sample, candidate)) {
        continue;
      }
      int inlier_count = 0;
      std::vector<Point2> inliers;
      for (const auto & point : calibration_samples_) {
        const double residual =
          std::abs(std::hypot(point.x - candidate.x, point.y - candidate.y) -
          candidate.radius);
        if (residual <= calibration_inlier_tolerance_) {
          ++inlier_count;
          inliers.push_back(point);
        }
      }
      if (inlier_count > best_count) {
        best_count = inlier_count;
        best = candidate;
        best_points = std::move(inliers);
      }
    }
    if (best_count < 3) {
      return false;
    }
    Circle refined;
    if (fit_circle(best_points, refined)) {
      best = refined;
    }
    return true;
  }

  bool finish_calibration()
  {
    Circle circle;
    if (!ransac_circle(circle) && !fit_circle(calibration_samples_, circle)) {
      RCLCPP_WARN(get_logger(), "calibration rejected: circle fit failed");
      reset_calibration_window();
      return false;
    }
    orbit_center_x_ = circle.x;
    orbit_center_y_ = circle.y;
    orbit_radius_ = circle.radius;
    return true;
  }

  void reset_calibration_window()
  {
    calibration_start_ = now_seconds();
    calibration_samples_.clear();
  }

  void run_centering(double now_s, const robomini_interfaces::msg::TargetDetection * target)
  {
    publish_aim(centering_yaw_, centering_pitch_);
    if (!is_near_angles(centering_yaw_, centering_pitch_, home_tolerance_)) {
      return;
    }
    home_yaw_ = centering_yaw_;
    home_pitch_ = centering_pitch_;
    orbit_center_x_ = cx_;
    orbit_center_y_ = cy_;
    enter_state(kReady, now_s);
    set_pending_reference(target);
    RCLCPP_INFO(
      get_logger(), "automatic centering complete: home=(%.2f, %.2f)deg",
      rad_to_deg(home_yaw_), rad_to_deg(home_pitch_));
  }

  void run_ready(
    double now_s,
    const robomini_interfaces::msg::TargetDetection * target,
    bool new_detection)
  {
    publish_aim(home_yaw_, home_pitch_);
    if (target == nullptr) {
      if (now_s - last_pending_time_ > switch_reacquire_timeout_) {
        has_previous_center_ = false;
        has_switch_candidate_ = false;
        switch_candidate_count_ = 0;
      }
      return;
    }
    last_pending_time_ = now_s;

    if (new_detection && (motion_mode_ == "fixed" || motion_mode_ == "random_fixed")) {
      begin_aiming(*target, now_s, motion_mode_ + " pending target");
      return;
    }
    if (new_detection && continuous_after_first_shot_ && shot_count_ > 0) {
      begin_aiming(*target, now_s, "continuous pending target");
      return;
    }
    if (new_detection) {
      if (final_target_ready()) {
        ++final_target_count_;
        if (final_target_count_ >= final_target_confirm_frames_) {
          begin_aiming(*target, now_s, "final target");
        }
        return;
      }
      final_target_count_ = 0;
      if (detect_target_switch(*target)) {
        begin_aiming(*target, now_s, "new pending target");
      }
    }
  }

  bool detect_target_switch(const robomini_interfaces::msg::TargetDetection & target)
  {
    const Point2 center{target.center_x, target.center_y};
    if (!has_previous_center_) {
      previous_center_ = center;
      has_previous_center_ = true;
      has_switch_candidate_ = false;
      switch_candidate_count_ = 0;
      return false;
    }
    if (!has_switch_candidate_) {
      const double jump = distance(center, previous_center_);
      previous_center_ = center;
      if (jump >= switch_jump_) {
        switch_candidate_center_ = center;
        has_switch_candidate_ = true;
        switch_candidate_count_ = 1;
      }
      return false;
    }
    if (distance(center, switch_candidate_center_) <= switch_jump_) {
      ++switch_candidate_count_;
    } else {
      switch_candidate_center_ = center;
      switch_candidate_count_ = 1;
    }
    previous_center_ = center;
    if (switch_candidate_count_ < switch_confirm_frames_) {
      return false;
    }
    has_switch_candidate_ = false;
    switch_candidate_count_ = 0;
    return true;
  }

  void begin_aiming(
    const robomini_interfaces::msg::TargetDetection & target,
    double now_s,
    const std::string & reason)
  {
    switch_phase_ = std::atan2(
      target.center_y - orbit_center_y_, target.center_x - orbit_center_x_);
    switch_time_ = now_s;
    enter_state(kAiming, now_s);
    RCLCPP_INFO(
      get_logger(), "%s at pixel=(%.1f, %.1f) phase=%.1fdeg",
      reason.c_str(), target.center_x, target.center_y, rad_to_deg(switch_phase_));
  }

  std::pair<double, double> predict_phase(double now_s) const
  {
    const double future = now_s + shot_lead_time_;
    const double elapsed = future - switch_time_;
    if (motion_mode_ == "small") {
      const double rate = omega_sign_ * omega_;
      return {switch_phase_ + rate * elapsed, rate};
    }
    if (motion_mode_ == "fixed" || motion_mode_ == "random_fixed") {
      return {switch_phase_, 0.0};
    }
    if (big_a_ && big_omega_ && big_t0_) {
      const double phase_switch = *big_omega_ * (switch_time_ - *big_t0_);
      const double phase_future = *big_omega_ * (future - *big_t0_);
      const double integrated =
        (2.090 - *big_a_) * elapsed +
        (*big_a_ / *big_omega_) *
        (std::cos(phase_switch) - std::cos(phase_future));
      const double phase = switch_phase_ + omega_sign_ * integrated;
      const double speed =
        *big_a_ * std::sin(phase_future) + (2.090 - *big_a_);
      return {phase, omega_sign_ * speed};
    }
    const double rate = omega_sign_ * rune_speed_;
    return {switch_phase_ + rate * elapsed, rate};
  }

  std::array<double, 4> pixel_to_home_angles(
    double pixel_x, double pixel_y, double phase_rate) const
  {
    const double dx_angle = std::atan2(pixel_x - cx_, fx_);
    const double dy_angle = std::atan2(pixel_y - cy_, fy_);
    double yaw = home_yaw_ + yaw_error_sign_ * dx_angle;
    double pitch = home_pitch_ + aim_pitch_offset_ - pitch_error_sign_ * dy_angle;

    const double phase = std::atan2(
      pixel_y - orbit_center_y_, pixel_x - orbit_center_x_);
    const double pixel_vx = -orbit_radius_ * std::sin(phase) * phase_rate;
    const double pixel_vy = orbit_radius_ * std::cos(phase) * phase_rate;
    const double dx = pixel_x - cx_;
    const double dy = pixel_y - cy_;
    const double yaw_vel =
      yaw_error_sign_ * fx_ * pixel_vx /
      std::max(1e-9, dx * dx + fx_ * fx_);
    const double pitch_vel =
      -pitch_error_sign_ * fy_ * pixel_vy /
      std::max(1e-9, dy * dy + fy_ * fy_);
    yaw = clamp(yaw, -yaw_limit_, yaw_limit_);
    pitch = clamp(pitch, pitch_min_, pitch_max_);
    return {yaw, pitch, yaw_vel, pitch_vel};
  }

  void run_aiming(double now_s)
  {
    const auto phase_result = predict_phase(now_s);
    const double pixel_x =
      orbit_center_x_ + orbit_radius_ * std::cos(phase_result.first);
    const double pixel_y =
      orbit_center_y_ + orbit_radius_ * std::sin(phase_result.first);
    const auto angles = pixel_to_home_angles(pixel_x, pixel_y, phase_result.second);
    aim_yaw_ = angles[0];
    aim_pitch_ = angles[1];
    publish_aim(aim_yaw_, aim_pitch_, angles[2], angles[3]);

    const bool aligned =
      std::abs(aim_yaw_ - feedback_->yaw) <= fire_tolerance_ &&
      std::abs(aim_pitch_ - feedback_->pitch) <= fire_tolerance_;
    if (aligned) {
      publish_fire(aim_yaw_, aim_pitch_);
      enter_state(kFire, now_s);
      ++shot_count_;
      RCLCPP_INFO(
        get_logger(), "fire: aim=(%.2f, %.2f)deg shots=%d",
        rad_to_deg(aim_yaw_), rad_to_deg(aim_pitch_), shot_count_);
    } else if (now_s - switch_time_ > max_aim_time_) {
      RCLCPP_WARN(get_logger(), "aim timeout; returning to rune centre");
      enter_state(kReturn, now_s);
    }
  }

  void run_fire_hold(double now_s)
  {
    if (now_s - state_started_ >= fire_hold_time_) {
      enter_state(kReturn, now_s);
    }
  }

  void run_return(
    double now_s,
    const robomini_interfaces::msg::TargetDetection * target)
  {
    publish_aim(home_yaw_, home_pitch_);
    if (now_s - state_started_ < return_delay_ ||
      !is_near_angles(home_yaw_, home_pitch_, return_tolerance_))
    {
      return;
    }
    if (continuous_after_first_shot_ && shot_count_ > 0 &&
      target != nullptr && !target->clipped)
    {
      begin_aiming(*target, now_s, "continuous pending target");
    } else {
      enter_state(kReady, now_s);
      set_pending_reference(target);
      RCLCPP_INFO(get_logger(), "returned to rune centre; ready");
    }
  }

  bool is_near_angles(double yaw, double pitch, double tolerance) const
  {
    return feedback_ &&
           std::abs(feedback_->yaw - yaw) <= tolerance &&
           std::abs(feedback_->pitch - pitch) <= tolerance;
  }

  void set_pending_reference(
    const robomini_interfaces::msg::TargetDetection * target)
  {
    if (target) {
      previous_center_ = {target->center_x, target->center_y};
      has_previous_center_ = true;
      last_pending_time_ = now_seconds();
    } else {
      has_previous_center_ = false;
      last_pending_time_ = -1e9;
    }
    has_switch_candidate_ = false;
    switch_candidate_count_ = 0;
  }

  void finish_all_modes(double now_s)
  {
    robomini_interfaces::msg::VisionToGimbal idle;
    idle.mode = kModeIdle;
    command_pub_->publish(idle);
    commanding_ = false;
    finished_count_ = 0;
    enter_state(kFinished, now_s);
    RCLCPP_INFO(get_logger(), "all four rune modes completed; tracker stopped");
  }

  void publish_aim(
    double yaw, double pitch,
    double yaw_vel = 0.0, double pitch_vel = 0.0)
  {
    robomini_interfaces::msg::VisionToGimbal command;
    command.mode = kModeAim;
    command.yaw = yaw;
    command.pitch = pitch;
    command.yaw_vel = yaw_vel;
    command.pitch_vel = pitch_vel;
    command.yaw_acc = 0.0;
    command.pitch_acc = 0.0;
    command_pub_->publish(command);
    commanding_ = true;
  }

  void publish_fire(double yaw, double pitch)
  {
    robomini_interfaces::msg::VisionToGimbal command;
    command.mode = kModeFire;
    command.yaw = yaw;
    command.pitch = pitch;
    command_pub_->publish(command);
  }

  void enter_state(const std::string & state, double now_s)
  {
    state_ = state;
    state_started_ = now_s;
    final_target_count_ = 0;
    publish_state(now_s, true);
  }

  void publish_state(double now_s, bool force = false)
  {
    if (!force && now_s - last_state_publish_ < 0.25) {
      return;
    }
    std_msgs::msg::String message;
    message.data = state_;
    state_pub_->publish(message);
    last_state_publish_ = now_s;
  }

  void become_idle(const std::string & reason)
  {
    if (commanding_) {
      robomini_interfaces::msg::VisionToGimbal idle;
      idle.mode = kModeIdle;
      command_pub_->publish(idle);
      RCLCPP_WARN(get_logger(), "tracker inactive: %s", reason.c_str());
    }
    commanding_ = false;
    state_ = kCalibrating;
    state_started_ = now_seconds();
    calibration_start_ = -1.0;
    calibration_anchor_yaw_ = 0.0;
    calibration_anchor_pitch_ = 0.0;
    calibration_samples_.clear();
    set_pending_reference(nullptr);
    final_target_count_ = 0;
    finished_count_ = 0;
    shot_count_ = 0;
    processed_detection_serial_ = -1;
  }

  void on_rune_mode(const std::string & text)
  {
    Json::Value root;
    Json::CharReaderBuilder builder;
    std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
    std::string errors;
    std::istringstream stream(text);
    if (!Json::parseFromStream(builder, stream, &root, &errors) || !root.isObject()) {
      RCLCPP_WARN(get_logger(), "cannot parse rune mode JSON: %s", errors.c_str());
      return;
    }
    const std::string mode = root.get("mode", "").asString();
    if (mode == "fixed" || mode == "random_fixed" || mode == "small" || mode == "big") {
      motion_mode_ = mode;
    }
    if (mode != "big" || !root["a"].isNumeric() ||
      !root["omega"].isNumeric() || !root["t0"].isNumeric())
    {
      return;
    }
    const double a = root["a"].asDouble();
    const double omega = root["omega"].asDouble();
    const double t0 = root["t0"].asDouble();
    if (!std::isfinite(a) || !std::isfinite(omega) || !std::isfinite(t0) ||
      std::abs(omega) < 1e-9)
    {
      return;
    }
    big_a_ = a;
    big_omega_ = omega;
    big_t0_ = t0;
  }

  std::string detections_topic_;
  std::string camera_info_topic_;
  std::string feedback_topic_;
  std::string command_topic_;
  std::string state_topic_;
  std::string side_;
  std::string rune_state_topic_;
  std::string rune_mode_topic_;
  std::string target_state_;
  double detection_timeout_{};
  double camera_info_timeout_{};
  double feedback_timeout_{};
  double home_yaw_{};
  double home_pitch_{};
  double home_tolerance_{};
  double omega_{};
  double omega_sign_{};
  double shot_lead_time_{};
  double aim_pitch_offset_{};
  double max_aim_time_{};
  double fire_tolerance_{};
  double fire_hold_time_{};
  double return_delay_{};
  double return_tolerance_{};
  double calibration_duration_{};
  int calibration_min_samples_{};
  int calibration_ransac_iterations_{};
  double calibration_inlier_tolerance_{};
  double min_orbit_radius_{};
  double max_orbit_radius_{};
  double max_orbit_center_offset_{};
  double switch_jump_{};
  int switch_confirm_frames_{};
  double switch_reacquire_timeout_{};
  int final_target_active_count_{};
  int final_target_confirm_frames_{};
  int finished_active_count_{};
  int finished_confirm_frames_{};
  bool continuous_after_first_shot_{};
  double yaw_limit_{};
  double pitch_min_{};
  double pitch_max_{};
  double yaw_error_sign_{};
  double pitch_error_sign_{};

  double fx_{};
  double fy_{};
  double cx_{};
  double cy_{};
  double camera_info_time_{-1e9};
  double detections_time_{-1e9};
  double feedback_time_{-1e9};
  int detection_serial_{};
  int processed_detection_serial_{-1};
  std::optional<robomini_interfaces::msg::TargetDetectionArray> detections_;
  std::optional<robomini_interfaces::msg::GimbalToVision> feedback_;

  std::string state_{kCalibrating};
  double state_started_{-1e9};
  bool commanding_{};
  double last_state_publish_{-1e9};
  double calibration_start_{-1.0};
  double calibration_anchor_yaw_{};
  double calibration_anchor_pitch_{};
  std::vector<Point2> calibration_samples_;
  double orbit_center_x_{};
  double orbit_center_y_{};
  double orbit_radius_{};
  double centering_yaw_{};
  double centering_pitch_{};
  Point2 previous_center_{};
  bool has_previous_center_{};
  Point2 switch_candidate_center_{};
  bool has_switch_candidate_{};
  int switch_candidate_count_{};
  double last_pending_time_{-1e9};
  int final_target_count_{};
  int finished_count_{};
  int shot_count_{};
  double switch_time_{-1e9};
  double switch_phase_{};
  double aim_yaw_{};
  double aim_pitch_{};
  std::string motion_mode_{"small"};
  double rune_speed_{};
  std::optional<double> big_a_;
  std::optional<double> big_omega_;
  std::optional<double> big_t0_;

  rclcpp::Publisher<robomini_interfaces::msg::VisionToGimbal>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<robomini_interfaces::msg::TargetDetectionArray>::SharedPtr
    detections_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::GimbalToVision>::SharedPtr feedback_sub_;
  rclcpp::Subscription<robomini_interfaces::msg::RuneState>::SharedPtr rune_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr rune_mode_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
