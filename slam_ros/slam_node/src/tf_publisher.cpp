#include "zkyd_mola/slam_node/tf_publisher.hpp"

namespace zkyd::slam_node {
namespace {

Status stateError(const char* operation, const char* message) {
  return Status::error(ErrorCode::InvalidState, "tf_publisher", operation,
                       message);
}

}  // namespace

TfPublisher::TfPublisher(rclcpp_lifecycle::LifecycleNode& node)
    : broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(node)) {}

Status TfPublisher::activate() {
  if (active_) return stateError("activate", "TF publisher is already active");
  active_ = true;
  has_published_ = false;
  last_publish_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  return Status::okStatus();
}

Status TfPublisher::deactivate() {
  if (!active_) return stateError("deactivate", "TF publisher is not active");
  active_ = false;
  return Status::okStatus();
}

Status TfPublisher::publish(
    const geometry_msgs::msg::TransformStamped& transform) {
  if (!active_) return stateError("publish", "TF publisher is not active");
  const rclcpp::Time stamp(transform.header.stamp, RCL_ROS_TIME);
  if (stamp.nanoseconds() <= 0 || transform.header.frame_id.empty() ||
      transform.child_frame_id.empty() ||
      transform.header.frame_id == transform.child_frame_id) {
    return Status::error(ErrorCode::InvalidData, "tf_publisher", "publish",
                         "TF frame ids or timestamp are invalid");
  }
  broadcaster_->sendTransform(transform);
  last_publish_time_ = stamp;
  has_published_ = true;
  return Status::okStatus();
}

}  // namespace zkyd::slam_node
