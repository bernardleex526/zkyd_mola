#pragma once

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "zkyd_mola/core/status.hpp"

namespace zkyd::slam_node {

// Publishes the canonical TF chain on a single /tf broadcaster:
//  - map -> odom via publish() (the SLAM engine's global correction), and
//  - odom -> base_link via publishOdomToBase() from the source plugin's
//    continuous canonical odometry callback.
// The single broadcaster guarantees that /tf has exactly one publisher for
// both canonical edges. Nothing is broadcast before activate().
class TfPublisher {
 public:
  explicit TfPublisher(rclcpp_lifecycle::LifecycleNode& node);

  Status activate();
  Status deactivate();

  // Publishes map -> odom. Rejects invalid frame ids and non-positive
  // timestamps.
  Status publish(const geometry_msgs::msg::TransformStamped& transform);

  // Publishes the canonical odom -> base_link TF from the source plugin's
  // canonical odometry. Rejects invalid frame ids, non-positive timestamps,
  // and timestamps that are not strictly newer than the last odometry TF
  // published (out-of-order odometry is dropped).
  Status publishOdomToBase(const nav_msgs::msg::Odometry& odometry);

  bool active() const noexcept { return active_; }
  bool hasPublished() const noexcept { return has_published_; }
  bool hasPublishedOdomToBase() const noexcept {
    return has_published_odom_to_base_;
  }
  rclcpp::Time lastPublishTime() const { return last_publish_time_; }
  rclcpp::Time lastOdomToBaseTime() const { return last_odom_to_base_time_; }

 private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_to_base_time_{0, 0, RCL_ROS_TIME};
  bool active_ = false;
  bool has_published_ = false;
  bool has_published_odom_to_base_ = false;
};

}  // namespace zkyd::slam_node
