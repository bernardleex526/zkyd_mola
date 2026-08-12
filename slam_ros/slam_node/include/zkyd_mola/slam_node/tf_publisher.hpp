#pragma once

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "zkyd_mola/core/status.hpp"

namespace zkyd::slam_node {

class TfPublisher {
 public:
  explicit TfPublisher(rclcpp_lifecycle::LifecycleNode& node);

  Status activate();
  Status deactivate();
  Status publish(const geometry_msgs::msg::TransformStamped& transform);
  bool active() const noexcept { return active_; }
  bool hasPublished() const noexcept { return has_published_; }
  rclcpp::Time lastPublishTime() const { return last_publish_time_; }

 private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Time last_publish_time_{0, 0, RCL_ROS_TIME};
  bool active_ = false;
  bool has_published_ = false;
};

}  // namespace zkyd::slam_node
