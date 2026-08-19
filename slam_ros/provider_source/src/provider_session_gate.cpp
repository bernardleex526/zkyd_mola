#include "zkyd_mola/provider_source/provider_session_gate.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <lifecycle_msgs/msg/state.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>

namespace zkyd::provider_source {
namespace {

Status gateError(ErrorCode code, std::string operation, std::string message) {
  return Status::error(code, "provider_source", std::move(operation),
                       std::move(message));
}

Status canonicalFrameName(const std::string& name, const char* role) {
  if (name.empty()) {
    return gateError(ErrorCode::InvalidData, role, "frame name is empty");
  }
  if (name == "camera_init" || name == "body") {
    return gateError(ErrorCode::InvalidData, role,
                     std::string{"vendor frame alias is forbidden: "} + name);
  }
  return Status::okStatus();
}

Result<TimestampNs> timestampFromRos(
    const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U) {
    return Result<TimestampNs>::failure(
        gateError(ErrorCode::InvalidData, "timestamp",
                  "ROS timestamp is invalid"));
  }
  const TimestampNs seconds = stamp.sec;
  if (seconds > (std::numeric_limits<TimestampNs>::max() - stamp.nanosec) /
                    1'000'000'000LL) {
    return Result<TimestampNs>::failure(
        gateError(ErrorCode::InvalidData, "timestamp",
                  "ROS timestamp overflows"));
  }
  const TimestampNs result =
      seconds * 1'000'000'000LL + static_cast<TimestampNs>(stamp.nanosec);
  if (result <= 0) {
    return Result<TimestampNs>::failure(gateError(
        ErrorCode::InvalidData, "timestamp", "timestamp must be non-zero"));
  }
  return Result<TimestampNs>::success(result);
}

Result<Pose3D> poseFromRos(const geometry_msgs::msg::Pose& pose) {
  Pose3D converted;
  converted.t =
      Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  converted.q = Eigen::Quaterniond(pose.orientation.w, pose.orientation.x,
                                   pose.orientation.y, pose.orientation.z);
  if (const Status status = validatePose(converted); !status.isOk()) {
    return Result<Pose3D>::failure(
        gateError(status.code, "odometryPose", std::move(status.message)));
  }
  return Result<Pose3D>::success(std::move(converted));
}

Result<Matrix6d> covarianceFromRos(
    const geometry_msgs::msg::PoseWithCovariance& pose) {
  // ROS Pose covariance: [Tx, Ty, Tz, Rx, Ry, Rz]. The core contract uses
  // the Pose3 tangent order: [Rx, Ry, Rz, Tx, Ty, Tz].
  static constexpr std::array<std::size_t, 6> permutation{3, 4, 5, 0, 1, 2};
  std::array<double, 36> source{};
  for (std::size_t index = 0; index < 36; ++index) {
    source[index] = pose.covariance[index];
  }
  Matrix6d converted;
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      converted(static_cast<Eigen::Index>(row),
                static_cast<Eigen::Index>(column)) =
          source[permutation[row] * 6 + permutation[column]];
    }
  }
  if (const Status status = validateCovariance(converted); !status.isOk()) {
    return Result<Matrix6d>::failure(
        gateError(status.code, "odometryCovariance", std::move(status.message)));
  }
  return Result<Matrix6d>::success(std::move(converted));
}

const sensor_msgs::msg::PointField* findField(
    const sensor_msgs::msg::PointCloud2& message, const char* name) {
  const auto found =
      std::find_if(message.fields.begin(), message.fields.end(),
                   [name](const auto& field) { return field.name == name; });
  return found == message.fields.end() ? nullptr : &*found;
}

Result<PointCloud> pointCloudFromRos(
    const sensor_msgs::msg::PointCloud2& message) {  const std::size_t count =
      static_cast<std::size_t>(message.width) * message.height;
  if (count == 0U) {
    return Result<PointCloud>::failure(
        gateError(ErrorCode::InvalidData, "pointCloud", "point cloud is empty"));
  }
  if (message.point_step == 0U ||
      message.row_step != message.point_step * message.width ||
      message.data.size() <
          static_cast<std::size_t>(message.row_step) * message.height) {
    return Result<PointCloud>::failure(
        gateError(ErrorCode::InvalidData, "pointCloud",
                  "point cloud buffer layout is inconsistent"));
  }
  for (const char* name : {"x", "y", "z"}) {
    const auto* field = findField(message, name);
    if (field == nullptr ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        field->count != 1U) {
      return Result<PointCloud>::failure(
          gateError(ErrorCode::InvalidData, "pointCloud",
                    std::string{"missing FLOAT32 field: "} + name));
    }
  }
  const auto* intensity_field = findField(message, "intensity");
  if (intensity_field != nullptr &&
      (intensity_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
       intensity_field->count != 1U)) {
    return Result<PointCloud>::failure(
        gateError(ErrorCode::InvalidData, "pointCloud",
                  "intensity field must be FLOAT32 when present"));
  }

  try {
    PointCloud converted;
    converted.points.reserve(count);
    sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
    if (intensity_field != nullptr) {
      sensor_msgs::PointCloud2ConstIterator<float> intensity(message,
                                                              "intensity");
      for (std::size_t index = 0; index < count;
           ++index, ++x, ++y, ++z, ++intensity) {
        converted.points.push_back({*x, *y, *z, *intensity});
      }
    } else {
      for (std::size_t index = 0; index < count; ++index, ++x, ++y, ++z) {
        converted.points.push_back({*x, *y, *z, 0.0F});
      }
    }
    if (const Status status = validatePointCloud(converted); !status.isOk()) {
      return Result<PointCloud>::failure(
          gateError(status.code, "pointCloud", std::move(status.message)));
    }
    return Result<PointCloud>::success(std::move(converted));
  } catch (const std::exception& exception) {
    return Result<PointCloud>::failure(
        gateError(ErrorCode::InvalidData, "pointCloud", exception.what()));
  }
}

HealthState providerHealthFromStatus(std::uint8_t health) {
  // ProviderRuntimeStatusV1 health values map 1:1 onto core HealthState.
  if (health == slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_HEALTHY) {
    return HealthState::Healthy;
  }
  if (health ==
      slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_DEGRADED) {
    return HealthState::Degraded;
  }
  return HealthState::Error;
}

}  // namespace

Result<LocalMapFrame> convertProviderFrame(
    const slam_interfaces::msg::ProviderFrameV1& message,
    std::uint32_t supported_contract_minor) {
  if (message.contract_minor > supported_contract_minor) {
    return Result<LocalMapFrame>::failure(
        gateError(ErrorCode::InvalidData, "convertFrame",
                  "frame contract_minor is newer than supported"));
  }
  if (const Status status = canonicalFrameName(message.odom_frame, "odom_frame");
      !status.isOk()) {
    return Result<LocalMapFrame>::failure(status);
  }
  if (const Status status = canonicalFrameName(message.base_frame, "base_frame");
      !status.isOk()) {
    return Result<LocalMapFrame>::failure(status);
  }
  if (message.odom_frame == message.base_frame) {
    return Result<LocalMapFrame>::failure(
        gateError(ErrorCode::InvalidData, "convertFrame",
                  "odom and base frames must be distinct"));
  }
  if (const Status status =
          canonicalFrameName(message.local_cloud.header.frame_id,
                             "cloud_frame");
      !status.isOk()) {
    return Result<LocalMapFrame>::failure(status);
  }
  auto timestamp = timestampFromRos(message.measurement_stamp);
  if (!timestamp.ok()) {
    return Result<LocalMapFrame>::failure(timestamp.status);
  }
  if (!std::isfinite(message.quality) || message.quality < 0.0F ||
      message.quality > 1.0F) {
    return Result<LocalMapFrame>::failure(gateError(
        ErrorCode::InvalidData, "convertFrame",
        "quality must be finite and within [0, 1]"));
  }
  if (message.local_cloud.header.stamp.sec !=
          message.measurement_stamp.sec ||
      message.local_cloud.header.stamp.nanosec !=
          message.measurement_stamp.nanosec) {
    return Result<LocalMapFrame>::failure(gateError(
        ErrorCode::InvalidData, "convertFrame",
        "local cloud stamp does not match the measurement stamp"));
  }
  auto pose = poseFromRos(message.odom_pose.pose);
  if (!pose.ok()) {
    return Result<LocalMapFrame>::failure(pose.status);
  }
  auto covariance = covarianceFromRos(message.odom_pose);
  if (!covariance.ok()) {
    return Result<LocalMapFrame>::failure(covariance.status);
  }
  auto cloud = pointCloudFromRos(message.local_cloud);
  if (!cloud.ok()) {
    return Result<LocalMapFrame>::failure(cloud.status);
  }

  LocalMapFrame frame;
  frame.keyframe_id = message.frame_sequence;
  frame.timestamp_ns = *timestamp.value;
  frame.odom_frame = message.odom_frame;
  frame.base_frame = message.base_frame;
  frame.cloud_frame = message.local_cloud.header.frame_id;
  frame.T_odom_base = std::move(*pose.value);
  frame.local_cloud = std::move(*cloud.value);
  frame.odom_covariance = std::move(*covariance.value);
  frame.quality = message.quality;
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return Result<LocalMapFrame>::failure(
        gateError(status.code, "convertFrame", std::move(status.message)));
  }
  return Result<LocalMapFrame>::success(std::move(frame));
}

struct ProviderSessionGate::Impl {
  ProviderSessionConfig config;
  bool configured = false;
  struct Established {
    std::string provider_id;
    std::string provider_instance;
    std::string session_id;
    std::uint64_t stream_revision = 0;
  };
  std::optional<Established> established;
  // Highest accepted frame_sequence in the current stream. Stored as the
  // last value (not last+1) so UINT64_MAX cannot overflow: after a
  // UINT64_MAX frame every subsequent sequence compares as duplicate.
  std::optional<std::uint64_t> last_sequence;
  TimestampNs last_status_ns = 0;
  TimestampNs last_update_ns = 0;
  // Sticky protocol error: a frame carried a higher revision than the
  // handshake. Only a new-stream handshake (first, session change, or
  // higher revision) or reset() clears it; ordinary same-stream heartbeats
  // must not.
  bool protocol_error = false;
  std::string protocol_error_message;
  // Transient state reported by the provider status; a healthy heartbeat
  // recovers it.
  HealthState provider_health_state = HealthState::Healthy;
  std::string provider_health_message;
  bool provider_active = true;
  ProviderSessionMetrics metrics;
};

ProviderSessionGate::ProviderSessionGate()
    : impl_(std::make_unique<Impl>()) {}

ProviderSessionGate::~ProviderSessionGate() = default;

Status ProviderSessionGate::configure(const ProviderSessionConfig& config) {
  if (config.heartbeat_timeout_ns <= 0) {
    return gateError(ErrorCode::InvalidConfig, "configure",
                     "heartbeat_timeout_ns must be positive");
  }
  impl_->config = config;
  impl_->configured = true;
  reset();
  return Status::okStatus();
}

void ProviderSessionGate::reset() {
  impl_->established.reset();
  impl_->last_sequence.reset();
  impl_->last_status_ns = 0;
  impl_->last_update_ns = 0;
  impl_->protocol_error = false;
  impl_->protocol_error_message.clear();
  impl_->provider_health_state = HealthState::Healthy;
  impl_->provider_health_message.clear();
  impl_->provider_active = true;
  impl_->metrics = ProviderSessionMetrics{};
}

void ProviderSessionGate::acceptStatus(
    const slam_interfaces::msg::ProviderRuntimeStatusV1& message,
    TimestampNs now_ns) {
  if (!impl_->configured) return;
  const auto& config = impl_->config;
  const auto discard = [this]() { ++impl_->metrics.statuses_discarded; };
  if (message.contract_minor > config.contract_minor ||
      message.provider_id.empty() || message.provider_instance.empty() ||
      message.session_id.empty() ||
      (!config.provider_id.empty() &&
       message.provider_id != config.provider_id) ||
      (!config.provider_instance.empty() &&
       message.provider_instance != config.provider_instance) ||
      (!config.session_id.empty() && message.session_id != config.session_id)) {
    discard();
    return;
  }
  if (message.health != slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_HEALTHY &&
      message.health != slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_DEGRADED &&
      message.health != slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_ERROR) {
    discard();
    return;
  }
  const bool lifecycle_known =
      message.lifecycle_state == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED ||
      message.lifecycle_state == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE ||
      message.lifecycle_state == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE ||
      message.lifecycle_state == lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED;
  if (!lifecycle_known) {
    discard();
    return;
  }
  // Same session with an older revision is an out-of-order heartbeat; keep
  // the current handshake. A different session always establishes a fresh
  // handshake (a provider restart may reset the revision).
  if (impl_->established &&
      message.session_id == impl_->established->session_id &&
      message.stream_revision < impl_->established->stream_revision) {
    discard();
    return;
  }
  // Sequence tracking is only reset when the handshake establishes a new
  // stream: first handshake, session change, or same-session higher
  // revision. Same-session/same-revision heartbeats keep it.
  const bool new_stream =
      !impl_->established ||
      message.session_id != impl_->established->session_id ||
      (message.session_id == impl_->established->session_id &&
       message.stream_revision > impl_->established->stream_revision);
  const bool session_changed =
      !impl_->established ||
      message.session_id != impl_->established->session_id;
  if (new_stream) {
    impl_->established = Impl::Established{message.provider_id,
                                           message.provider_instance,
                                           message.session_id,
                                           message.stream_revision};
    impl_->last_sequence.reset();
    impl_->protocol_error = false;
    impl_->protocol_error_message.clear();
    if (session_changed) ++impl_->metrics.session_changes;
  }
  ++impl_->metrics.statuses_accepted;
  impl_->provider_health_state =
      providerHealthFromStatus(message.health);
  impl_->provider_health_message = message.health_message;
  impl_->provider_active =
      message.lifecycle_state ==
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  impl_->last_status_ns = now_ns;
  impl_->last_update_ns = now_ns;
}

Result<LocalMapFrame> ProviderSessionGate::acceptFrame(
    const slam_interfaces::msg::ProviderFrameV1& message, TimestampNs now_ns) {
  if (!impl_->configured) {
    return Result<LocalMapFrame>::failure(
        gateError(ErrorCode::InvalidState, "acceptFrame",
                  "gate is not configured"));
  }
  const auto reject = [this, now_ns](Status status) {
    ++impl_->metrics.frames_rejected;
    impl_->last_update_ns = now_ns;
    return Result<LocalMapFrame>::failure(std::move(status));
  };
  if (message.contract_minor > impl_->config.contract_minor) {
    return reject(gateError(ErrorCode::InvalidData, "acceptFrame",
                            "frame contract_minor is newer than supported"));
  }
  if (!impl_->established) {
    return reject(gateError(ErrorCode::InvalidState, "acceptFrame",
                            "no provider status handshake yet"));
  }
  const auto& established = *impl_->established;
  if (message.provider_id != established.provider_id ||
      message.provider_instance != established.provider_instance) {
    return reject(gateError(ErrorCode::InvalidData, "acceptFrame",
                            "provider identity does not match the handshake"));
  }
  if (message.session_id != established.session_id) {
    return reject(gateError(ErrorCode::InvalidData, "acceptFrame",
                            "session does not match the handshake"));
  }
  if (message.stream_revision < established.stream_revision) {
    return reject(gateError(ErrorCode::InvalidData, "acceptFrame",
                            "frame carries a stale stream revision"));
  }
  if (message.stream_revision > established.stream_revision) {
    ++impl_->metrics.unhandshaked_revision_frames;
    impl_->protocol_error = true;
    impl_->protocol_error_message =
        "frame revision " + std::to_string(message.stream_revision) +
        " exceeds handshaked revision " +
        std::to_string(established.stream_revision) +
        "; awaiting a status handshake";
    return reject(gateError(ErrorCode::InvalidState, "acceptFrame",
                            impl_->protocol_error_message));
  }
  // Strict sequence tracking against the highest accepted sequence.
  // Duplicates (equal or older) are rejected; gaps are counted but the
  // frame is accepted. Storing last_sequence (not last_sequence + 1)
  // makes UINT64_MAX safe: after accepting UINT64_MAX every subsequent
  // sequence compares as duplicate and no larger sequence exists.
  if (impl_->last_sequence.has_value()) {
    if (message.frame_sequence <= *impl_->last_sequence) {
      ++impl_->metrics.duplicate_frames;
      return reject(gateError(ErrorCode::InvalidData, "acceptFrame",
                              "duplicate frame_sequence"));
    }
    if (message.frame_sequence > *impl_->last_sequence + 1U) {
      impl_->metrics.gap_events +=
          message.frame_sequence - *impl_->last_sequence - 1U;
    }
  }
  impl_->last_sequence = message.frame_sequence;

  auto converted = convertProviderFrame(message, impl_->config.contract_minor);
  if (!converted.ok()) {
    return reject(std::move(converted.status));
  }
  ++impl_->metrics.frames_accepted;
  impl_->last_update_ns = now_ns;
  return converted;
}

bool ProviderSessionGate::heartbeatStale(TimestampNs now_ns) const {
  if (!impl_->configured || impl_->last_status_ns <= 0) return false;
  // A clock that moved backwards cannot establish freshness: treat the
  // heartbeat as stale instead of letting the subtraction overflow or
  // wrongly report fresh.
  if (now_ns < impl_->last_status_ns) return true;
  return now_ns - impl_->last_status_ns > impl_->config.heartbeat_timeout_ns;
}

ModuleHealth ProviderSessionGate::health(TimestampNs now_ns) const {
  ModuleHealth result;
  if (!impl_->configured) {
    result.message = "gate is not configured";
    return result;
  }
  result.updated_at_ns = impl_->last_update_ns;
  // Sticky protocol error: only a new-stream handshake or reset() clears.
  if (impl_->protocol_error) {
    result.state = HealthState::Error;
    result.last_error = ErrorCode::InvalidState;
    result.message = impl_->protocol_error_message;
    return result;
  }
  if (!impl_->established) {
    result.state = HealthState::Degraded;
    result.message = "no provider status handshake yet";
    return result;
  }
  if (heartbeatStale(now_ns)) {
    result.state = HealthState::Degraded;
    result.message = "provider heartbeat is stale";
    return result;
  }
  // Transient provider-reported health: recovered by a healthy heartbeat.
  if (impl_->provider_health_state == HealthState::Error) {
    result.state = HealthState::Error;
    result.message = impl_->provider_health_message.empty()
                         ? "provider reports an error"
                         : impl_->provider_health_message;
    return result;
  }
  if (impl_->provider_health_state == HealthState::Degraded) {
    result.state = HealthState::Degraded;
    result.message = impl_->provider_health_message.empty()
                         ? "provider reports degraded health"
                         : impl_->provider_health_message;
    return result;
  }
  if (!impl_->provider_active) {
    result.state = HealthState::Degraded;
    result.message = "provider lifecycle is not active";
    return result;
  }
  result.message = "provider stream is healthy";
  return result;
}

ProviderSessionMetrics ProviderSessionGate::metrics() const {
  return impl_->metrics;
}

ProviderSessionGate::HandshakeState ProviderSessionGate::handshakeState() const {
  HandshakeState result;
  result.configured = impl_->configured;
  result.contract_minor = impl_->config.contract_minor;
  if (!impl_->established) return result;
  result.established = true;
  result.provider_id = impl_->established->provider_id;
  result.provider_instance = impl_->established->provider_instance;
  result.session_id = impl_->established->session_id;
  result.stream_revision = impl_->established->stream_revision;
  return result;
}

}  // namespace zkyd::provider_source
