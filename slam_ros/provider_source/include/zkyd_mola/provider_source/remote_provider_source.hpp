#pragma once

#include <cstdint>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/qos.hpp>
#include <slam_interfaces/msg/provider_frame_v1.hpp>
#include <slam_interfaces/msg/provider_localization_pose_v1.hpp>
#include <slam_interfaces/msg/provider_runtime_status_v1.hpp>
#include <string>

#include "zkyd_mola/core/types.hpp"
#include "zkyd_mola/provider_source/provider_session_gate.hpp"
#include "zkyd_mola/ros/lmr_source_plugin.hpp"

namespace rclcpp_lifecycle {
class LifecycleNode;
}

namespace zkyd::provider_source {

// LmrSourcePlugin that consumes a remote provider's V1 stream. It
// subscribes, under a parameterized provider namespace, to frame_v1,
// runtime_status_v1, the canonical odometry topic, and localization_pose_v1.
// Frames are gated by the ProviderSessionGate handshake/sequence state
// machine and delivered directly to the frame callback without reordering
// (the engine owns timestamp reordering). Canonical odometry is validated
// (legal message, strictly increasing timestamps) and forwarded to the
// optional odometry callback installed via setOdometryCallback(); with no
// callback the messages remain health/validation telemetry only. Localization
// poses are gated against the same session/revision handshake and validated
// against their own strictly-monotonic localization_sequence watermark,
// independent of the frame and odometry watermarks, then forwarded to the
// optional callback installed via setLocalizationCallback(); with no callback
// they remain telemetry only.
class RemoteProviderSource final : public LmrSourcePlugin {
 public:
  RemoteProviderSource();
  ~RemoteProviderSource() override;

  std::uint32_t apiVersion() const override;
  Status attachNode(rclcpp_lifecycle::LifecycleNode& node) override;
  Status detachNode() override;
  Status setFrameCallback(FrameCallback callback) override;
  Status setOdometryCallback(OdometryCallback callback) override;
  Status setLocalizationCallback(LocalizationCallback callback) override;
  Pose3D baseToCloud() const override;
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;

  ProviderSessionMetrics metrics() const;
  std::uint64_t odometryMessages() const;
  std::uint64_t localizationMessages() const;

  // Test seam: feeds a synthetic odometry message through the exact same
  // validation/dispatch path as the DDS subscription handler, without any
  // network traffic. Returns Ok when the message was dispatched to the
  // odometry callback (or consumed as telemetry when no callback is set),
  // InvalidState while the source is not active, and InvalidData for
  // illegal or non-strictly-increasing messages.
  Status injectOdometry(const nav_msgs::msg::Odometry& message);

  // Test seam: feeds a synthetic localization pose through the exact same
  // validation/dispatch path as the DDS subscription handler, without any
  // network traffic. Returns Ok when the message was dispatched to the
  // localization callback (or consumed as telemetry when no callback is
  // set), InvalidState while the source is not active, and InvalidData for
  // illegal messages, session/revision mismatches, or a non-strictly
  // increasing localization_sequence.
  Status injectLocalizationPose(
      const slam_interfaces::msg::ProviderLocalizationPoseV1& message);

  static rclcpp::QoS frameQos();
  static rclcpp::QoS statusQos();
  static rclcpp::QoS odometryQos();
  static rclcpp::QoS localizationQos();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd::provider_source
