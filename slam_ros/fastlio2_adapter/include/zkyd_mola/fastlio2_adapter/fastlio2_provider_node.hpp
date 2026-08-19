#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/qos.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/msg/provider_frame_v1.hpp>
#include <slam_interfaces/msg/provider_runtime_status_v1.hpp>
#include <string>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/core/types.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp"

namespace zkyd::fastlio2_adapter {

// The provider contract version this node implements (V1.0 semantics).
inline constexpr std::uint32_t kProviderContractMajor = 1;
inline constexpr std::uint32_t kProviderContractMinor = 0;

// Capability the provider data plane offers: a V1 frame stream. There is
// no canonical ProviderInfo constant for this, so the string is declared
// here and is freely extensible per the contract.
inline constexpr const char* kCapabilityProviderFrameV1 = "provider_frame_v1";

struct ProviderMetrics {
  std::uint64_t frames_published = 0;
  std::uint64_t odometry_published = 0;
  std::uint64_t keyframes_dropped_queue_overflow = 0;
  std::uint64_t invalid_inputs = 0;
  std::uint64_t conversion_failures = 0;
};

struct QueuedKeyframe {
  LocalMapFrame frame;
  std::string session_id;
  std::uint64_t stream_revision = 0;
  std::uint64_t frame_sequence = 0;
};

// Bounded FIFO for keyframes heading to the frame_v1 publisher. Sequences
// are assigned at enqueue time and are never reused, including for frames
// dropped by overflow (the oldest frame is dropped).
class KeyframeOutputQueue {
 public:
  explicit KeyframeOutputQueue(std::size_t capacity);

  // Enqueues a frame with a freshly assigned monotonic sequence. Returns
  // false when the queue was full: the oldest frame was dropped and the
  // overflow counter incremented. The returned sequence is valid in both
  // cases.
  bool push(LocalMapFrame frame, const std::string& session_id,
            std::uint64_t stream_revision, std::uint64_t& sequence);

  // Blocks until a frame is available or the queue is shut down and empty.
  std::optional<QueuedKeyframe> pop();

  // Stops future pushes from blocking pop: pop keeps draining the
  // remaining frames and then returns nullopt.
  void shutdown();

  std::uint64_t overflow_count() const;
  std::uint64_t next_sequence() const;
  std::size_t capacity() const noexcept { return capacity_; }

 private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<QueuedKeyframe> frames_;
  std::size_t capacity_;
  std::uint64_t next_sequence_ = 0;
  std::uint64_t overflow_ = 0;
  bool shutdown_ = false;
};

// Converts a canonical LocalMapFrame into a ProviderFrameV1 message. The
// private input frames are never used here: all frame ids come from the
// already-canonical LocalMapFrame. Fails when the frame is not canonical.
Result<slam_interfaces::msg::ProviderFrameV1> makeProviderFrameV1(
    const LocalMapFrame& frame, const std::string& provider_id,
    const std::string& provider_instance, const std::string& session_id,
    std::uint64_t stream_revision, std::uint64_t frame_sequence,
    std::uint32_t contract_minor);

// Generates an RFC 4122 v4-style UUID using only the standard library.
std::string generateUuidV4();

// Lifecycle node that consumes the FAST-LIO2 private odometry/cloud topics
// and serves the V1 provider contract under relative names (provider_info,
// frame_v1, odometry, runtime_status_v1, reset_session) inside a launch
// configurable namespace (default /slam/providers/fastlio2). It never
// publishes TF.
class FastLio2ProviderNode final : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit FastLio2ProviderNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~FastLio2ProviderNode() noexcept override;

  ProviderMetrics metrics() const;
  ModuleHealth health();

  static rclcpp::QoS frameQos();
  static rclcpp::QoS statusQos();
  static rclcpp::QoS odometryQos();

 protected:
  CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_error(
      const rclcpp_lifecycle::State& previous_state) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_callback_;
};

}  // namespace zkyd::fastlio2_adapter
