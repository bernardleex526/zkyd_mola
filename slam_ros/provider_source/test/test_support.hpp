#pragma once

#include <builtin_interfaces/msg/time.hpp>
#include <cstdint>
#include <lifecycle_msgs/msg/state.hpp>
#include <slam_interfaces/msg/provider_frame_v1.hpp>
#include <slam_interfaces/msg/provider_localization_pose_v1.hpp>
#include <slam_interfaces/msg/provider_runtime_status_v1.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>

namespace zkyd::provider_source::test {

inline builtin_interfaces::msg::Time stamp(std::int64_t nanoseconds) {
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(nanoseconds / 1'000'000'000LL);
  result.nanosec = static_cast<std::uint32_t>(nanoseconds % 1'000'000'000LL);
  return result;
}

inline sensor_msgs::msg::PointCloud2 cloud(
    std::int64_t nanoseconds, const std::string& frame_id = "lidar_link",
    float x = 1.0F, bool with_intensity = true) {
  sensor_msgs::msg::PointCloud2 result;
  result.header.stamp = stamp(nanoseconds);
  result.header.frame_id = frame_id;
  sensor_msgs::PointCloud2Modifier modifier(result);
  if (with_intensity) {
    modifier.setPointCloud2Fields(
        4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
        sensor_msgs::msg::PointField::FLOAT32, "z", 1,
        sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
        sensor_msgs::msg::PointField::FLOAT32);
  } else {
    modifier.setPointCloud2Fields(
        3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
        sensor_msgs::msg::PointField::FLOAT32, "z", 1,
        sensor_msgs::msg::PointField::FLOAT32);
  }
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x_iterator(result, "x");
  sensor_msgs::PointCloud2Iterator<float> y_iterator(result, "y");
  sensor_msgs::PointCloud2Iterator<float> z_iterator(result, "z");
  *x_iterator = x;
  *y_iterator = 2.0F;
  *z_iterator = 3.0F;
  if (with_intensity) {
    sensor_msgs::PointCloud2Iterator<float> intensity_iterator(result,
                                                                "intensity");
    *intensity_iterator = 4.0F;
  }
  return result;
}

inline slam_interfaces::msg::ProviderFrameV1 frame(
    std::uint64_t stream_revision, std::uint64_t sequence,
    std::int64_t nanoseconds, const std::string& session_id = "session-1") {
  slam_interfaces::msg::ProviderFrameV1 result;
  result.contract_minor = 0;
  result.provider_id = "test-provider";
  result.provider_instance = "provider-1";
  result.session_id = session_id;
  result.stream_revision = stream_revision;
  result.frame_sequence = sequence;
  result.measurement_stamp = stamp(nanoseconds);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.odom_pose.pose.orientation.w = 1.0;
  result.odom_pose.pose.position.x = static_cast<double>(sequence);
  for (std::size_t index = 0; index < 6; ++index) {
    result.odom_pose.covariance[index * 6 + index] =
        static_cast<double>(index + 1);
  }
  result.local_cloud = cloud(nanoseconds);
  result.quality = 1.0F;
  return result;
}

inline slam_interfaces::msg::ProviderRuntimeStatusV1 status(
    std::uint64_t stream_revision,
    const std::string& session_id = "session-1",
    std::int64_t nanoseconds = 0) {
  slam_interfaces::msg::ProviderRuntimeStatusV1 result;
  result.header.stamp = stamp(nanoseconds);
  result.contract_minor = 0;
  result.provider_id = "test-provider";
  result.provider_instance = "provider-1";
  result.session_id = session_id;
  result.stream_revision = stream_revision;
  result.mode = 0;
  result.lifecycle_state = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  result.health = 0;
  result.health_message = "ok";
  return result;
}

// A canonical, legal localization pose with the given localization_sequence,
// stream revision, session id, and measurement stamp (ns). Canonical frames
// map -> odom -> base_link, normalized identity quaternions, finite identity
// covariances, converged=true and quality=1.0.
inline slam_interfaces::msg::ProviderLocalizationPoseV1 localizationPose(
    std::uint64_t sequence, std::uint64_t stream_revision = 0,
    const std::string& session_id = "session-1",
    std::int64_t nanoseconds = 1'000'000'000) {
  slam_interfaces::msg::ProviderLocalizationPoseV1 result;
  result.contract_minor = 0;
  result.provider_id = "test-provider";
  result.provider_instance = "provider-1";
  result.session_id = session_id;
  result.stream_revision = stream_revision;
  result.localization_sequence = sequence;
  result.measurement_stamp = stamp(nanoseconds);
  result.map_frame = "map";
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.map_pose.pose.orientation.w = 1.0;
  result.map_pose.pose.position.x = static_cast<double>(sequence);
  result.odom_pose.pose.orientation.w = 1.0;
  result.odom_pose.pose.position.x = static_cast<double>(sequence);
  for (std::size_t index = 0; index < 6; ++index) {
    result.map_pose.covariance[index * 6 + index] = 1.0;
    result.odom_pose.covariance[index * 6 + index] = 1.0;
  }
  result.converged = true;
  result.quality = 1.0F;
  return result;
}

}  // namespace zkyd::provider_source::test
