#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>

namespace zkyd::fastlio2_adapter::test {

inline builtin_interfaces::msg::Time stamp(std::int64_t nanoseconds) {
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(nanoseconds / 1'000'000'000LL);
  result.nanosec = static_cast<std::uint32_t>(nanoseconds % 1'000'000'000LL);
  return result;
}

inline nav_msgs::msg::Odometry odometry(
    std::int64_t nanoseconds, double x = 0.0, double yaw = 0.0,
    const std::string& odom_frame = "camera_init",
    const std::string& base_frame = "body") {
  nav_msgs::msg::Odometry result;
  result.header.stamp = stamp(nanoseconds);
  result.header.frame_id = odom_frame;
  result.child_frame_id = base_frame;
  result.pose.pose.position.x = x;
  result.pose.pose.orientation.z = std::sin(yaw * 0.5);
  result.pose.pose.orientation.w = std::cos(yaw * 0.5);
  for (std::size_t index = 0; index < 6; ++index) {
    result.pose.covariance[index * 6 + index] = static_cast<double>(index + 1);
  }
  return result;
}

inline sensor_msgs::msg::PointCloud2 cloud(std::int64_t nanoseconds,
                                           float x = 1.0F,
                                           const std::string& frame = "body") {
  sensor_msgs::msg::PointCloud2 result;
  result.header.stamp = stamp(nanoseconds);
  result.header.frame_id = frame;
  sensor_msgs::PointCloud2Modifier modifier(result);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x_iterator(result, "x");
  sensor_msgs::PointCloud2Iterator<float> y_iterator(result, "y");
  sensor_msgs::PointCloud2Iterator<float> z_iterator(result, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity_iterator(result,
                                                             "intensity");
  *x_iterator = x;
  *y_iterator = 2.0F;
  *z_iterator = 3.0F;
  *intensity_iterator = 4.0F;
  return result;
}

}  // namespace zkyd::fastlio2_adapter::test
