#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rover_camera
{

class CompressedPreview : public rclcpp::Node
{
public:
  explicit CompressedPreview(const rclcpp::NodeOptions & options)
  : Node("camera_preview", options)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Source image topic; configured at startup.";
    const auto image_topic = declare_parameter<std::string>(
      "image_topic", "/camera/camera/color/image_raw", descriptor);
    descriptor.description = "Destination JPEG topic; configured at startup.";
    const auto compressed_topic = declare_parameter<std::string>(
      "compressed_topic", image_topic + "/compressed", descriptor);
    descriptor.description = "Maximum JPEG publication rate in Hz; finite and positive.";
    const auto max_rate_hz = declare_parameter<double>("max_rate_hz", 2.0, descriptor);
    descriptor.description = "JPEG quality from 1 to 100.";
    const auto jpeg_quality = declare_parameter<int64_t>("jpeg_quality", 90, descriptor);

    if (image_topic.empty()) {
      throw std::invalid_argument("image_topic must not be empty");
    }
    if (compressed_topic.empty() || compressed_topic == image_topic) {
      throw std::invalid_argument("compressed_topic must be non-empty and differ from image_topic");
    }
    if (!std::isfinite(max_rate_hz) || max_rate_hz <= 0.0) {
      throw std::invalid_argument("max_rate_hz must be finite and greater than zero");
    }
    const long double period_ns = 1.0e9L / static_cast<long double>(max_rate_hz);
    if (period_ns < 1.0L ||
      period_ns > static_cast<long double>(std::numeric_limits<int64_t>::max()))
    {
      throw std::invalid_argument("max_rate_hz must yield a representable positive nanosecond period");
    }
    if (jpeg_quality < 1 || jpeg_quality > 100) {
      throw std::invalid_argument("jpeg_quality must be between 1 and 100");
    }
    jpeg_options_ = {cv::IMWRITE_JPEG_QUALITY, static_cast<int>(jpeg_quality)};

    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(
      compressed_topic, rclcpp::SensorDataQoS().keep_last(1));
    // Separate groups let new frames replace the pending frame during JPEG work.
    image_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = image_group_;
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image) {
        std::lock_guard<std::mutex> lock(image_mutex_);
        latest_ = std::move(image);
      }, subscription_options);
    // Round up to avoid exceeding the requested rate through period truncation.
    timer_ = create_wall_timer(
      std::chrono::nanoseconds(static_cast<int64_t>(std::ceil(period_ns))),
      std::bind(&CompressedPreview::publish_latest, this), timer_group_);
  }

private:
  using Stamp = std::pair<int32_t, uint32_t>;

  void publish_latest()
  {
    const bool subscribed = publisher_->get_subscription_count() > 0 ||
      publisher_->get_intra_process_subscription_count() > 0;
    sensor_msgs::msg::Image::ConstSharedPtr image;
    {
      std::lock_guard<std::mutex> lock(image_mutex_);
      // Drain the slot so the timer never retains an old camera frame.
      image = std::move(latest_);
    }
    if (!subscribed || !image) {
      return;
    }
    const Stamp stamp{image->header.stamp.sec, image->header.stamp.nanosec};
    if (last_stamp_ && *last_stamp_ == stamp) {
      return;
    }
    // The timer group is mutually exclusive; failed frames are not retried.
    last_stamp_ = stamp;
    try {
      const auto bgr = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
      auto compressed = std::make_unique<sensor_msgs::msg::CompressedImage>();
      compressed->header = image->header;
      compressed->format = image->encoding + "; jpeg compressed bgr8";
      if (!cv::imencode(".jpg", bgr->image, compressed->data, jpeg_options_)) {
        throw std::runtime_error("OpenCV JPEG encoding returned false");
      }
      publisher_->publish(std::move(compressed));
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Camera preview compression failed: %s", error.what());
    }
  }

  std::mutex image_mutex_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_;
  std::optional<Stamp> last_stamp_;
  std::vector<int> jpeg_options_;
  rclcpp::CallbackGroup::SharedPtr image_group_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rover_camera

RCLCPP_COMPONENTS_REGISTER_NODE(rover_camera::CompressedPreview)
