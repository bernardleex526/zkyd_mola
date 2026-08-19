#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <functional>
#include <memory>

// Forward declarations matching the rosidl-generated shape of
// nav_msgs/msg/odometry.hpp (`template <class Allocator> struct Odometry_;`
// plus `using Odometry = Odometry_<std::allocator<void>>;`). The default
// setOdometryCallback implementation never touches the message, so
// consumers that do not opt into the continuous odometry channel do not
// need nav_msgs on their include path. Implementations that override the
// callback must include <nav_msgs/msg/odometry.hpp> (directly or
// transitively) in their translation unit.
namespace nav_msgs {
namespace msg {
template <typename Allocator = std::allocator<void>>
struct Odometry_;
using Odometry = Odometry_<std::allocator<void>>;
}  // namespace msg
}  // namespace nav_msgs

// Forward declaration matching the rosidl-generated shape of
// slam_interfaces/msg/ProviderLocalizationPoseV1.hpp
// (`template <class Allocator> struct ProviderLocalizationPoseV1_;`).
// The default setLocalizationCallback implementation never touches the
// message, so consumers that do not opt into the localization pose channel
// do not need slam_interfaces on their include path. Implementations that
// override the callback must include
// <slam_interfaces/msg/provider_localization_pose_v1.hpp> (directly or
// transitively) in their translation unit.
namespace slam_interfaces {
namespace msg {
template <typename Allocator = std::allocator<void>>
struct ProviderLocalizationPoseV1_;
using ProviderLocalizationPoseV1 =
    ProviderLocalizationPoseV1_<std::allocator<void>>;
}  // namespace msg
}  // namespace slam_interfaces

namespace rclcpp_lifecycle {
class LifecycleNode;
}

namespace zkyd {

class LmrSourcePlugin : public PluginBase {
 public:
  using FrameCallback = std::function<void(LocalMapFrame)>;
  using OdometryCallback = std::function<void(const nav_msgs::msg::Odometry&)>;
  using LocalizationCallback =
      std::function<void(const slam_interfaces::msg::ProviderLocalizationPoseV1&)>;

  virtual Status attachNode(rclcpp_lifecycle::LifecycleNode& node) = 0;
  virtual Status detachNode() = 0;
  virtual Status setFrameCallback(FrameCallback callback) = 0;
  virtual Pose3D baseToCloud() const = 0;

  // Optional continuous canonical odometry channel (phase 2C).
  //
  // A source that can provide continuous odometry installs the callback
  // here; the SLAM runtime (slam_node) converts these messages into the
  // canonical odom -> base_link TF. Contract:
  //  - The callback is invoked only while the source is active (after
  //    start(), before stop()/detachNode()) and only for legal messages
  //    with strictly increasing timestamps.
  //  - The delivered messages use canonical frames (odom -> base_link),
  //    never vendor aliases such as camera_init/body.
  //  - A provider that implements this channel MUST NOT publish TF itself:
  //    canonical odometry is the only source for slam_ros to publish
  //    odom -> base_link. The legacy in-process adapter keeps its TF
  //    fallback and reports this channel as unsupported instead.
  //
  // The default implementation reports the channel as unsupported, so
  // existing plugins keep compiling and running unchanged. slam_node treats
  // a non-ok result as "no continuous odometry channel" and does not fail
  // configuration.
  virtual Status setOdometryCallback(OdometryCallback /*callback*/) {
    return Status::error(ErrorCode::InvalidState, "lmr_source_plugin",
                         "setOdometryCallback",
                         "continuous canonical odometry is not supported by "
                         "this provider; the provider TF fallback applies");
  }

  // Optional continuous canonical localization pose channel (phase 3,
  // interface first cut).
  //
  // A source that can provide localized map-frame poses installs the callback
  // here; the SLAM runtime (slam_node) uses these messages for localization
  // output. Contract:
  //  - The callback is invoked only while the source is active (after
  //    start(), before stop()/detachNode()) and only for legal messages.
  //  - The delivered messages use canonical frames (map -> odom -> base_link),
  //    never vendor aliases.
  //  - A provider that implements this channel MUST NOT publish TF itself.
  //
  // The default implementation reports the channel as unsupported, so
  // existing plugins keep compiling and running unchanged. slam_node treats
  // a non-ok result as "no localization pose channel" and does not fail
  // configuration.
  virtual Status setLocalizationCallback(
      LocalizationCallback /*callback*/) {
    return Status::error(ErrorCode::InvalidState, "lmr_source_plugin",
                         "setLocalizationCallback",
                         "localization pose is not supported by this provider");
  }
};

}  // namespace zkyd
