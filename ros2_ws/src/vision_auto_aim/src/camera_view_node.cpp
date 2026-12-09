#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robomini_interfaces/msg/target_detection.hpp"
#include "robomini_interfaces/msg/target_detection_array.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"

struct TargetCandidate
{
  int center_x{};
  int center_y{};
  int radius{};
  double dark_fraction{};
  double blue_ratio{};
  int blue_pixels{};
  int circle_pixels{};
  std::string state;
  bool clipped{};
};

class CameraViewNode : public rclcpp::Node
{
public:
  CameraViewNode()
  : Node("camera_view_node")
  {
    image_topic_ = declare_parameter<std::string>("image_topic", "/camera/image_raw");
    detection_topic_ = declare_parameter<std::string>(
      "detection_topic", "/target_detections");
    tracker_state_topic_ = declare_parameter<std::string>(
      "tracker_state_topic", "/tracker_state");
    window_name_ = declare_parameter<std::string>("window_name", "ROBOMINI Camera");
    const auto get_int = [this](const std::string & name, std::int64_t value) {
        return static_cast<int>(declare_parameter<std::int64_t>(name, value));
      };
    const double display_rate = std::max(
      1.0, declare_parameter<double>("display_rate_hz", 30.0));
    black_value_threshold_ = std::clamp(
      get_int("black_value_threshold", 80), 0, 255);
    min_radius_ = std::max(1, get_int("min_radius_px", 45));
    max_radius_ = std::max(
      min_radius_, get_int("max_radius_px", 70));
    min_circle_distance_ = std::max(
      1, get_int("min_circle_distance_px", 80));
    hough_edge_threshold_ = std::max(
      1, get_int("hough_edge_threshold", 100));
    hough_circle_threshold_ = std::max(
      1, get_int("hough_circle_threshold", 42));
    min_dark_fraction_ = std::clamp(
      declare_parameter<double>("min_dark_fraction", 0.65), 0.0, 1.0);
    blue_hue_min_ = std::clamp(
      get_int("blue_hue_min", 85), 0, 179);
    blue_hue_max_ = std::clamp(
      get_int("blue_hue_max", 140), blue_hue_min_, 179);
    blue_saturation_min_ = std::clamp(
      get_int("blue_saturation_min", 100), 0, 255);
    blue_value_min_ = std::clamp(
      get_int("blue_value_min", 80), 0, 255);
    off_blue_ratio_ = std::max(
      0.0, declare_parameter<double>("off_blue_ratio", 0.015));
    active_blue_ratio_ = std::max(
      off_blue_ratio_, declare_parameter<double>("active_blue_ratio", 0.025));
    pending_blue_ratio_ = std::max(
      active_blue_ratio_, declare_parameter<double>("pending_blue_ratio", 0.095));

    detection_pub_ = create_publisher<robomini_interfaces::msg::TargetDetectionArray>(
      detection_topic_, 10);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});
    tracker_state_sub_ = create_subscription<std_msgs::msg::String>(
      tracker_state_topic_, 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        tracker_state_ = msg->data.empty() ? "UNKNOWN" : msg->data;
        tracker_state_time_ = now_seconds();
      });
    timer_ = create_timer(
      std::chrono::duration<double>(1.0 / display_rate),
      [this]() {process_latest_image();});

    RCLCPP_INFO(
      get_logger(), "camera_view_node started: image=%s detections=%s display=%.0fHz",
      image_topic_.c_str(), detection_topic_.c_str(), display_rate);
  }

  ~CameraViewNode() override
  {
    try {
      cv::destroyAllWindows();
    } catch (const cv::Exception &) {
    }
  }

private:
  double now_seconds() const
  {
    return static_cast<double>(now().nanoseconds()) * 1e-9;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    try {
      cv_bridge::CvImagePtr converted = cv_bridge::toCvCopy(msg, "bgr8");
      latest_image_ = converted->image.clone();
      latest_header_ = msg->header;
    } catch (const cv_bridge::Exception & exc) {
      RCLCPP_ERROR(get_logger(), "image conversion failed: %s", exc.what());
    }
  }

  cv::Mat create_blue_mask(const cv::Mat & hsv) const
  {
    cv::Mat mask;
    cv::inRange(
      hsv,
      cv::Scalar(blue_hue_min_, blue_saturation_min_, blue_value_min_),
      cv::Scalar(blue_hue_max_, 255, 255),
      mask);
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    return mask;
  }

  std::string classify_blue_ratio(double ratio) const
  {
    if (ratio >= pending_blue_ratio_) {
      return "pending";
    }
    if (ratio >= active_blue_ratio_) {
      return "active";
    }
    if (ratio <= off_blue_ratio_) {
      return "off";
    }
    return "unknown";
  }

  std::vector<TargetCandidate> detect_black_circles(
    const cv::Mat & hsv, const cv::Mat & blue_mask) const
  {
    std::vector<cv::Mat> channels;
    cv::split(hsv, channels);
    cv::Mat value;
    cv::GaussianBlur(channels[2], value, cv::Size(7, 7), 1.5);

    std::vector<cv::Vec3f> raw_circles;
    cv::HoughCircles(
      value, raw_circles, cv::HOUGH_GRADIENT, 1.2, min_circle_distance_,
      hough_edge_threshold_, hough_circle_threshold_, min_radius_, max_radius_);

    std::vector<TargetCandidate> result;
    for (const auto & circle : raw_circles) {
      const int x = cvRound(circle[0]);
      const int y = cvRound(circle[1]);
      const int radius = cvRound(circle[2]);
      const int sample_radius = std::max(1, static_cast<int>(radius * 0.75));
      const int left = std::max(0, x - sample_radius);
      const int right = std::min(value.cols, x + sample_radius + 1);
      const int top = std::max(0, y - sample_radius);
      const int bottom = std::min(value.rows, y + sample_radius + 1);
      if (left >= right || top >= bottom) {
        continue;
      }

      int dark_count = 0;
      int sample_count = 0;
      for (int py = top; py < bottom; ++py) {
        for (int px = left; px < right; ++px) {
          const int dx = px - x;
          const int dy = py - y;
          if (dx * dx + dy * dy > sample_radius * sample_radius) {
            continue;
          }
          ++sample_count;
          if (value.at<std::uint8_t>(py, px) < black_value_threshold_) {
            ++dark_count;
          }
        }
      }
      if (sample_count == 0) {
        continue;
      }
      const double dark_fraction =
        static_cast<double>(dark_count) / static_cast<double>(sample_count);
      if (dark_fraction < min_dark_fraction_) {
        continue;
      }

      const int circle_left = std::max(0, x - radius);
      const int circle_right = std::min(value.cols, x + radius + 1);
      const int circle_top = std::max(0, y - radius);
      const int circle_bottom = std::min(value.rows, y + radius + 1);
      int circle_pixels = 0;
      int blue_pixels = 0;
      for (int py = circle_top; py < circle_bottom; ++py) {
        for (int px = circle_left; px < circle_right; ++px) {
          const int dx = px - x;
          const int dy = py - y;
          if (dx * dx + dy * dy > radius * radius) {
            continue;
          }
          ++circle_pixels;
          if (blue_mask.at<std::uint8_t>(py, px) > 0) {
            ++blue_pixels;
          }
        }
      }
      if (circle_pixels == 0) {
        continue;
      }

      const bool clipped =
        x - radius < 0 || y - radius < 0 ||
        x + radius >= value.cols || y + radius >= value.rows;
      const double blue_ratio =
        static_cast<double>(blue_pixels) / static_cast<double>(circle_pixels);
      result.push_back(TargetCandidate{
        x, y, radius, dark_fraction, blue_ratio, blue_pixels, circle_pixels,
        clipped ? "unknown" : classify_blue_ratio(blue_ratio), clipped});
    }
    return result;
  }

  void draw_tracker_state(cv::Mat & image) const
  {
    std::string state = tracker_state_;
    if (now_seconds() - tracker_state_time_ > 2.0) {
      state = "OFFLINE";
    }
    const std::string text = "TRACKER: " + state;
    constexpr double scale = 0.9;
    constexpr int thickness = 2;
    int baseline = 0;
    const cv::Size size = cv::getTextSize(
      text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
    constexpr int left = 12;
    constexpr int top = 12;
    cv::rectangle(
      image, cv::Point(left, top),
      cv::Point(left + size.width + 20, top + size.height + baseline + 18),
      cv::Scalar(20, 20, 20), cv::FILLED);

    cv::Scalar color(180, 180, 180);
    if (state == "READY") {
      color = cv::Scalar(0, 255, 0);
    } else if (state == "AIMING") {
      color = cv::Scalar(0, 255, 255);
    } else if (state == "FIRE" || state == "FINISHED") {
      color = cv::Scalar(0, 0, 255);
    } else if (state == "RETURN") {
      color = cv::Scalar(255, 180, 0);
    } else if (state == "CALIBRATING") {
      color = cv::Scalar(255, 255, 0);
    } else if (state == "CENTERING") {
      color = cv::Scalar(255, 120, 0);
    }
    cv::putText(
      image, text, cv::Point(left + 10, top + size.height + 8),
      cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
  }

  void publish_detections(const std::vector<TargetCandidate> & circles)
  {
    robomini_interfaces::msg::TargetDetectionArray message;
    message.header = latest_header_;
    for (const auto & target : circles) {
      robomini_interfaces::msg::TargetDetection detection;
      detection.center_x = target.center_x;
      detection.center_y = target.center_y;
      detection.radius = target.radius;
      detection.dark_fraction = target.dark_fraction;
      detection.blue_ratio = target.blue_ratio;
      detection.blue_pixels = target.blue_pixels;
      detection.circle_pixels = target.circle_pixels;
      detection.state = target.state;
      detection.clipped = target.clipped;
      message.detections.push_back(detection);
    }
    detection_pub_->publish(message);
  }

  void process_latest_image()
  {
    if (latest_image_.empty()) {
      return;
    }

    cv::Mat hsv;
    cv::cvtColor(latest_image_, hsv, cv::COLOR_BGR2HSV);
    const cv::Mat blue_mask = create_blue_mask(hsv);
    cv::Mat annotated = latest_image_.clone();
    const auto circles = detect_black_circles(hsv, blue_mask);

    int pending = 0;
    int active = 0;
    int off = 0;
    int unknown = 0;
    for (const auto & target : circles) {
      if (target.state == "pending") {
        ++pending;
      } else if (target.state == "active") {
        ++active;
      } else if (target.state == "off") {
        ++off;
      } else {
        ++unknown;
      }
      cv::rectangle(
        annotated,
        cv::Point(target.center_x - target.radius, target.center_y - target.radius),
        cv::Point(target.center_x + target.radius, target.center_y + target.radius),
        cv::Scalar(0, 0, 255), 3);
      char label[64];
      std::snprintf(label, sizeof(label), "%s %.3f", target.state.c_str(), target.blue_ratio);
      int label_y = target.center_y - target.radius - 8;
      if (label_y < 18) {
        label_y = target.center_y - target.radius + 20;
      }
      cv::Scalar color(0, 165, 255);
      if (target.state == "pending") {
        color = cv::Scalar(0, 255, 0);
      } else if (target.state == "active") {
        color = cv::Scalar(0, 255, 255);
      } else if (target.state == "off") {
        color = cv::Scalar(200, 200, 200);
      }
      cv::putText(
        annotated, label,
        cv::Point(std::max(0, target.center_x - target.radius), label_y),
        cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }

    draw_tracker_state(annotated);
    publish_detections(circles);

    const std::array<int, 4> counts{pending, active, off, unknown};
    if (static_cast<int>(circles.size()) != last_circle_count_ ||
      counts != last_state_counts_)
    {
      RCLCPP_INFO(
        get_logger(), "detected black circles: %zu; pending=%d active=%d off=%d unknown=%d",
        circles.size(), pending, active, off, unknown);
      last_circle_count_ = static_cast<int>(circles.size());
      last_state_counts_ = counts;
    }

    try {
      if (!window_created_) {
        cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
        cv::resizeWindow(window_name_, 1280, 720);
        window_created_ = true;
      }
      cv::imshow(window_name_, annotated);
      const int key = cv::waitKey(1) & 0xFF;
      if (key == 'q' || key == 'Q' || key == 27) {
        rclcpp::shutdown();
        return;
      }
      if (cv::getWindowProperty(window_name_, cv::WND_PROP_VISIBLE) < 1) {
        rclcpp::shutdown();
      }
    } catch (const cv::Exception & exc) {
      RCLCPP_ERROR(get_logger(), "cannot display camera image: %s", exc.what());
      rclcpp::shutdown();
    }
  }

  std::string image_topic_;
  std::string detection_topic_;
  std::string tracker_state_topic_;
  std::string window_name_;
  int black_value_threshold_{80};
  int min_radius_{45};
  int max_radius_{70};
  int min_circle_distance_{80};
  int hough_edge_threshold_{100};
  int hough_circle_threshold_{42};
  double min_dark_fraction_{0.65};
  int blue_hue_min_{85};
  int blue_hue_max_{140};
  int blue_saturation_min_{100};
  int blue_value_min_{80};
  double off_blue_ratio_{0.015};
  double active_blue_ratio_{0.025};
  double pending_blue_ratio_{0.095};
  cv::Mat latest_image_;
  std_msgs::msg::Header latest_header_;
  bool window_created_{};
  int last_circle_count_{-1};
  std::array<int, 4> last_state_counts_{-1, -1, -1, -1};
  std::string tracker_state_{"WAITING"};
  double tracker_state_time_{-1e9};
  rclcpp::Publisher<robomini_interfaces::msg::TargetDetectionArray>::SharedPtr detection_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tracker_state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraViewNode>());
  rclcpp::shutdown();
  return 0;
}
