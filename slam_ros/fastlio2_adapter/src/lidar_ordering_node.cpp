#include "zkyd_mola/fastlio2_adapter/timestamp_reorder.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

namespace zkyd_mola::fastlio2_adapter {

class LidarOrderingNode final : public rclcpp::Node {
 public:
  LidarOrderingNode() : Node("lidar_ordering") {
    const auto input_topic = declare_parameter<std::string>(
        "input_topic", "/livox/lidar");
    const auto output_topic = declare_parameter<std::string>(
        "output_topic", "/zkyd_mola/lidar_ordered");
    const auto reorder_window_ms = declare_parameter<double>(
        "reorder_window_ms", 0.0);
    const auto queue_depth = declare_parameter<int64_t>("queue_depth", 100);
    if (reorder_window_ms < 0.0) {
      throw std::invalid_argument("reorder_window_ms must be non-negative");
    }
    if (queue_depth < 1) {
      throw std::invalid_argument("queue_depth must be positive");
    }

    reorder_window_ns_ = static_cast<std::int64_t>(
        reorder_window_ms * 1'000'000.0);
    buffer_ = std::make_unique<Buffer>(reorder_window_ns_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(queue_depth)))
                   .best_effort()
                   .durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic,
                                                                  qos);
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic, qos,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr message) {
          on_message(std::move(message));
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(1),
                               [this]() { flush_expired(); });

    RCLCPP_INFO(
        get_logger(),
        "ordering PointCloud2 input='%s' output='%s' window=%.3f ms queue=%ld",
        input_topic.c_str(), output_topic.c_str(), reorder_window_ms, queue_depth);
  }

 private:
  using Cloud = sensor_msgs::msg::PointCloud2::SharedPtr;
  using Buffer = TimestampReorderBuffer<Cloud>;

  void on_message(Cloud message) {
    auto stamp_ns = rclcpp::Time(message->header.stamp).nanoseconds();
    std::lock_guard<std::mutex> lock(mutex_);
    ++received_count_;
    last_arrival_ = std::chrono::steady_clock::now();
    has_arrival_ = true;
    if (reorder_window_ns_ == 0) {
      stamp_ns = monotonic_timestamp_.normalize(stamp_ns);
      message->header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1'000'000'000);
      message->header.stamp.nanosec =
          static_cast<std::uint32_t>(stamp_ns % 1'000'000'000);
      publish_cloud(message);
      return;
    }
    buffer_->push(stamp_ns, std::move(message),
                  [this](Cloud cloud) { publish_cloud(cloud); });
  }

  void flush_expired() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_arrival_ || buffer_->pending_count() == 0) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now - last_arrival_ < std::chrono::nanoseconds(reorder_window_ns_)) {
      return;
    }
    buffer_->flush(
        [this](Cloud cloud) { publish_cloud(cloud); });
    const auto dropped = buffer_->dropped_late_count();
    if (dropped != logged_dropped_count_) {
      RCLCPP_WARN(
          get_logger(),
          "dropped %zu late PointCloud2 messages after reorder watermark",
          dropped);
      logged_dropped_count_ = dropped;
    }
    has_arrival_ = false;
  }

  void publish_cloud(const Cloud& cloud) {
    ++published_count_;
    publisher_->publish(*cloud);
    if (published_count_ % 100U == 0U) {
      RCLCPP_INFO(get_logger(), "forwarded PointCloud2 messages: received=%zu published=%zu",
                  received_count_, published_count_);
    }
  }

  using Clock = std::chrono::steady_clock;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<Buffer> buffer_;
  MonotonicTimestamp monotonic_timestamp_;
  std::mutex mutex_;
  Clock::time_point last_arrival_{};
  std::int64_t reorder_window_ns_{0};
  std::size_t logged_dropped_count_{0};
  std::size_t received_count_{0};
  std::size_t published_count_{0};
  bool has_arrival_{false};
};

}  // namespace zkyd_mola::fastlio2_adapter

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<
                 zkyd_mola::fastlio2_adapter::LidarOrderingNode>());
  } catch (const std::exception& exception) {
    fprintf(stderr, "lidar_ordering_node: %s\n", exception.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
