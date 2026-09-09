#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <vector>

#include "zkyd_mola/core/types.hpp"
#include "zkyd_mola/ros/lmr_source_plugin.hpp"

namespace zkyd::fastlio2_adapter {

struct AdapterConfig {
  std::string odometry_topic = "/Odometry";
  std::string local_cloud_topic = "/cloud_registered_body";
  std::string input_odom_frame = "camera_init";
  std::string input_base_frame = "body";
  std::string input_cloud_frame = "body";
  std::string odom_frame = "odom";
  std::string base_frame = "base_link";
  std::string cloud_frame = "body";
  TimestampNs sync_window_ns = 50'000'000;
  TimestampNs message_timeout_ns = 200'000'000;
  std::size_t queue_capacity = 100;
  double keyframe_distance_m = 1.0;
  double keyframe_rotation_rad = 0.25;
  TimestampNs keyframe_max_interval_ns = 1'000'000'000;
  // Static base <- incoming odometry child (FAST-LIO body/IMU).
  Pose3D T_base_body;
  std::optional<Eigen::Vector3d> observation_origin;
  // Static base <- incoming point cloud. Applied once by the SLAM host.
  Pose3D T_base_cloud;
};

struct AdapterMetrics {
  std::uint64_t synchronized_pairs = 0;
  std::uint64_t keyframes_emitted = 0;
  std::uint64_t duplicate_odometry = 0;
  std::uint64_t duplicate_cloud = 0;
  std::uint64_t unmatched_odometry_dropped = 0;
  std::uint64_t unmatched_cloud_dropped = 0;
  std::uint64_t late_frame_dropped = 0;
  std::uint64_t late_tf_suppressed = 0;
  std::uint64_t invalid_messages = 0;
};

struct PipelineUpdate {
  std::vector<LocalMapFrame> keyframes;
  // Canonical odometry (canonical odom/base frames) for the newest valid,
  // strictly time-increasing odometry message. This is the single
  // conversion source: the legacy adapter derives its TF broadcast from
  // it and the provider node publishes it directly; the provider node
  // itself never creates a TF broadcaster.
  std::optional<nav_msgs::msg::Odometry> canonical_odometry;
};

Result<Matrix6d> convertRosCovariance(const std::array<double, 36>& covariance);

class FastLio2Pipeline {
 public:
  FastLio2Pipeline();
  ~FastLio2Pipeline();

  FastLio2Pipeline(const FastLio2Pipeline&) = delete;
  FastLio2Pipeline& operator=(const FastLio2Pipeline&) = delete;

  Status configure(const AdapterConfig& config);
  void reset();
  Result<PipelineUpdate> addOdometry(const nav_msgs::msg::Odometry& message);
  Result<PipelineUpdate> addCloud(const sensor_msgs::msg::PointCloud2& message);
  AdapterMetrics metrics() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class FastLio2Adapter final : public LmrSourcePlugin {
 public:
  FastLio2Adapter();
  ~FastLio2Adapter() override;

  std::uint32_t apiVersion() const override;
  Status attachNode(rclcpp_lifecycle::LifecycleNode& node) override;
  Status detachNode() override;
  Status setFrameCallback(FrameCallback callback) override;
  Pose3D baseToCloud() const override;
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;

  AdapterMetrics metrics() const;
  static rclcpp::QoS odometryQos();
  static rclcpp::QoS cloudQos();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd::fastlio2_adapter
