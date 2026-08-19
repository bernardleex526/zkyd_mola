#pragma once

#include <cstdint>
#include <memory>
#include <slam_interfaces/msg/provider_frame_v1.hpp>
#include <slam_interfaces/msg/provider_runtime_status_v1.hpp>
#include <string>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/core/types.hpp"

namespace zkyd::provider_source {

// Highest ProviderFrameV1/ProviderRuntimeStatusV1 contract minor this
// package implements (V1.0 semantics).
inline constexpr std::uint32_t kSupportedContractMinor = 0;

// Converts a ProviderFrameV1 message into a LocalMapFrame. Strictly
// validates the contract minor, canonical non-empty odom/base/cloud frame
// names (vendor aliases camera_init and body are forbidden), the
// measurement stamp, a finite pose/quaternion/covariance/quality, and the
// PointCloud2 layout (FLOAT32 x/y/z, optional FLOAT32 intensity); NaN/Inf
// points are rejected. keyframe_id is taken from frame_sequence.
Result<LocalMapFrame> convertProviderFrame(
    const slam_interfaces::msg::ProviderFrameV1& message,
    std::uint32_t supported_contract_minor = kSupportedContractMinor);

// Handshake and stream-sequencing configuration. Identity/session fields
// are expected values; an empty value matches any non-empty field.
struct ProviderSessionConfig {
  std::string provider_id;
  std::string provider_instance;
  std::string session_id;
  std::uint32_t contract_minor = kSupportedContractMinor;
  TimestampNs heartbeat_timeout_ns = 2'000'000'000;
};

struct ProviderSessionMetrics {
  std::uint64_t statuses_accepted = 0;
  std::uint64_t statuses_discarded = 0;
  std::uint64_t session_changes = 0;
  std::uint64_t frames_accepted = 0;
  std::uint64_t frames_rejected = 0;
  std::uint64_t unhandshaked_revision_frames = 0;
  std::uint64_t duplicate_frames = 0;
  std::uint64_t gap_events = 0;
};

// Tracks the provider stream state machine: runtime status messages
// handshake the session id and stream revision; frames are accepted only
// for the handshaked session/revision with strict sequence tracking
// (duplicates rejected, gaps counted but accepted). Sequence tracking
// persists across same-session/same-revision heartbeats and is reset only
// when a handshake establishes a new stream (first handshake, session
// change, or same-session higher revision). Older sessions/revisions are
// discarded; a frame carrying a higher revision without a status handshake
// sets a sticky protocol ERROR that only a new-stream handshake or
// reset() clears. Provider-reported health values and lifecycle state are
// propagated into health(); a healthy heartbeat recovers them (they are
// not sticky).
class ProviderSessionGate {
 public:
  ProviderSessionGate();
  ~ProviderSessionGate();

  ProviderSessionGate(const ProviderSessionGate&) = delete;
  ProviderSessionGate& operator=(const ProviderSessionGate&) = delete;

  Status configure(const ProviderSessionConfig& config);
  void reset();

  // Handshake: establishes the current session/revision or refreshes the
  // heartbeat. Older sessions/revisions are ignored. Same-stream heartbeats
  // keep sequence tracking; invalid health/lifecycle values are discarded.
  // Provider-reported health and lifecycle ACTIVE semantics are captured.
  void acceptStatus(
      const slam_interfaces::msg::ProviderRuntimeStatusV1& message,
      TimestampNs now_ns);

  Result<LocalMapFrame> acceptFrame(
      const slam_interfaces::msg::ProviderFrameV1& message,
      TimestampNs now_ns);

  bool heartbeatStale(TimestampNs now_ns) const;
  ModuleHealth health(TimestampNs now_ns) const;
  ProviderSessionMetrics metrics() const;

  // Minimal const read-only snapshot of the handshake state, for sibling
  // channels (e.g. the localization pose channel) that need to gate their
  // messages against the same provider/session/revision handshake that
  // frames use, without consuming a frame sequence. No existing gate logic
  // is modified.
  struct HandshakeState {
    bool configured = false;
    bool established = false;
    std::string provider_id;
    std::string provider_instance;
    std::string session_id;
    std::uint64_t stream_revision = 0;
    std::uint32_t contract_minor = 0;
  };
  HandshakeState handshakeState() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd::provider_source
