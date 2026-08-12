#include "zkyd_mola/slam_node/output_publishers.hpp"

#include <string>

namespace zkyd::slam_node {
namespace {

Status stateError(const char* operation, const char* message) {
  return Status::error(ErrorCode::InvalidState, "output_publishers", operation,
                       message);
}

}  // namespace

OutputPublishers::OutputPublishers(rclcpp_lifecycle::LifecycleNode& node) {
  pose_ = node.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/slam/pose", rclcpp::QoS(10).reliable().durability_volatile());
  odometry_ = node.create_publisher<nav_msgs::msg::Odometry>(
      "/slam/odometry", rclcpp::QoS(10).reliable().durability_volatile());
  path_ = node.create_publisher<nav_msgs::msg::Path>(
      "/slam/path", rclcpp::QoS(1).reliable().transient_local());
  map_points_ = node.create_publisher<sensor_msgs::msg::PointCloud2>(
      "/slam/map_points", rclcpp::QoS(1).reliable().transient_local());
  occupancy_ = node.create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/map", rclcpp::QoS(1).reliable().transient_local());
  loop_markers_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
      "/slam/loop_markers", rclcpp::QoS(1).reliable().transient_local());
}

Status OutputPublishers::activate() {
  if (active_) return stateError("activate", "publishers are already active");
  pose_->on_activate();
  odometry_->on_activate();
  path_->on_activate();
  map_points_->on_activate();
  occupancy_->on_activate();
  loop_markers_->on_activate();
  published_trajectory_revision_ = 0;
  published_map_revision_ = 0;
  published_marker_trajectory_revision_ = 0;
  published_loop_markers_ = 0;
  active_ = true;
  return Status::okStatus();
}

Status OutputPublishers::deactivate() {
  if (!active_) {
    return stateError("deactivate", "publishers are not active");
  }
  loop_markers_->on_deactivate();
  occupancy_->on_deactivate();
  map_points_->on_deactivate();
  path_->on_deactivate();
  odometry_->on_deactivate();
  pose_->on_deactivate();
  active_ = false;
  return Status::okStatus();
}

Status OutputPublishers::publish(const RosOutputBatch& batch) {
  if (!active_) return stateError("publish", "publishers are not active");
  if (batch.pose.has_value()) pose_->publish(*batch.pose);
  if (batch.odometry.has_value()) odometry_->publish(*batch.odometry);
  if (batch.path.has_value() && batch.trajectory_revision != 0U &&
      batch.trajectory_revision != published_trajectory_revision_) {
    path_->publish(*batch.path);
    published_trajectory_revision_ = batch.trajectory_revision;
  }
  if (batch.map_points.has_value() && batch.map_revision != 0U &&
      batch.map_revision != published_map_revision_) {
    map_points_->publish(*batch.map_points);
    if (batch.occupancy.has_value()) occupancy_->publish(*batch.occupancy);
    published_map_revision_ = batch.map_revision;
  }
  if (batch.loop_markers.markers.size() != published_loop_markers_ ||
      batch.trajectory_revision != published_marker_trajectory_revision_) {
    loop_markers_->publish(batch.loop_markers);
    published_loop_markers_ = batch.loop_markers.markers.size();
    published_marker_trajectory_revision_ = batch.trajectory_revision;
  }
  return Status::okStatus();
}

}  // namespace zkyd::slam_node
