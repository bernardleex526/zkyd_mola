#pragma once

#include <cstdint>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/slam_node/ros_conversions.hpp"

namespace zkyd::slam_node {

class OutputPublishers {
 public:
  explicit OutputPublishers(rclcpp_lifecycle::LifecycleNode& node);

  Status activate();
  Status deactivate();
  Status publish(const RosOutputBatch& batch);
  bool active() const noexcept { return active_; }

 private:
  rclcpp_lifecycle::LifecyclePublisher<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr
      odometry_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr path_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      map_points_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
      occupancy_;
  rclcpp_lifecycle::LifecyclePublisher<
      visualization_msgs::msg::MarkerArray>::SharedPtr loop_markers_;
  RevisionId published_trajectory_revision_ = 0;
  RevisionId published_map_revision_ = 0;
  RevisionId published_marker_trajectory_revision_ = 0;
  std::size_t published_loop_markers_ = 0;
  bool active_ = false;
};

}  // namespace zkyd::slam_node
