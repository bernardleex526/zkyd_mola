#include "zkyd_mola/ros/frame_transforms.hpp"
#include "zkyd_mola/provider_source/remote_provider_source.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/msg/provider_localization_pose_v1.hpp>

#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace zkyd::provider_source {
namespace {

Status sourceError(ErrorCode code, std::string operation,
                   std::string message) {
  return Status::error(code, "provider_source", std::move(operation),
                       std::move(message));
}

// Converts a builtin_interfaces Time into a monotonic-safe nanosecond
// count. Returns 0 when the stamp is invalid (negative, out-of-range
// nanosecond field, or non-positive total).
TimestampNs odometryStampNs(const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U) return 0;
  const TimestampNs seconds = stamp.sec;
  if (seconds > (std::numeric_limits<TimestampNs>::max() - stamp.nanosec) /
                    1'000'000'000LL) {
    return 0;
  }
  return seconds * 1'000'000'000LL + static_cast<TimestampNs>(stamp.nanosec);
}

bool finite(double value) { return std::isfinite(value); }

// Legality checks for the canonical odometry channel: positive stamp, the
// canonical odom -> base_link frames, finite pose, and a normalized
// quaternion. Vendor aliases (body, camera_init, ...) are rejected so the
// TF graph only ever registers canonical frame names.
bool legalCanonicalOdometry(const nav_msgs::msg::Odometry& message,
                            std::string& reason) {
  if (odometryStampNs(message.header.stamp) == 0) {
    reason = "odometry timestamp is invalid";
    return false;
  }
  if (message.header.frame_id.empty() || message.child_frame_id.empty()) {
    reason = "odometry frame ids must not be empty";
    return false;
  }
  if (message.header.frame_id == message.child_frame_id) {
    reason = "odometry frame ids must be distinct";
    return false;
  }
  // The canonical odometry channel is defined on the odom -> base_link edge.
  // Vendor aliases (e.g. body for the base frame) are rejected here so the
  // TF graph never registers a non-canonical frame name. This mirrors the
  // canonical-frame enforcement applied to frame_v1 keyframes by the session
  // gate (provider_session_gate.cpp).
  if (message.header.frame_id != "odom" ||
      message.child_frame_id != "base_link") {
    reason = "odometry frame ids are not canonical (expected odom -> base_link)";
    return false;
  }
  const geometry_msgs::msg::Point& position = message.pose.pose.position;
  if (!finite(position.x) || !finite(position.y) || !finite(position.z)) {
    reason = "odometry position must be finite";
    return false;
  }
  const geometry_msgs::msg::Quaternion& orientation =
      message.pose.pose.orientation;
  if (!finite(orientation.x) || !finite(orientation.y) ||
      !finite(orientation.z) || !finite(orientation.w)) {
    reason = "odometry orientation must be finite";
    return false;
  }
  const double norm = std::sqrt(orientation.x * orientation.x +
                                orientation.y * orientation.y +
                                orientation.z * orientation.z +
                                orientation.w * orientation.w);
  if (std::abs(norm - 1.0) > 1e-3) {
    reason = "odometry orientation must be normalized";
    return false;
  }
  return true;
}

// A localization frame name must be canonical (map, odom, or base_link) and
// non-empty. Vendor aliases (camera_init, body, ...) are forbidden exactly
// like the frame_v1/odometry canonical-frame enforcement in the session gate
// and this file. Phase-3 V1 keeps the canonical set fixed; if a configurable
// map frame is later introduced (a frames.map parameter), a custom map frame
// name can be allowed here without rewriting the rest of the check.
bool legalLocalizationFrame(const std::string& name, const char* role,
                            std::string& reason) {
  if (name.empty()) {
    reason = std::string{role} + " frame is empty";
    return false;
  }
  if (name != "map" && name != "odom" && name != "base_link") {
    if (name == "camera_init" || name == "body") {
      reason = std::string{role} +
               " vendor frame alias is forbidden: " + name;
    } else {
      reason = std::string{role} +
               " is not a canonical frame (expected map/odom/base_link): " +
               name;
    }
    return false;
  }
  return true;
}

// Validates a geometry_msgs Pose: finite translation, finite quaternion that
// is normalized to within 1e-6 (matching slam_core_api validatePose), and a
// finite 36-element covariance. Localization is stricter than the odometry
// channel (1e-3): the map-frame registration pose feeds downstream consumers
// directly, so the tightest tolerable tolerance is enforced.
bool legalLocalizationPose(const geometry_msgs::msg::PoseWithCovariance& pose,
                           const char* role, std::string& reason) {
  const geometry_msgs::msg::Point& position = pose.pose.position;
  if (!finite(position.x) || !finite(position.y) || !finite(position.z)) {
    reason = std::string{role} + " position must be finite";
    return false;
  }
  const geometry_msgs::msg::Quaternion& orientation = pose.pose.orientation;
  if (!finite(orientation.x) || !finite(orientation.y) ||
      !finite(orientation.z) || !finite(orientation.w)) {
    reason = std::string{role} + " orientation must be finite";
    return false;
  }
  const double norm = std::sqrt(orientation.x * orientation.x +
                                orientation.y * orientation.y +
                                orientation.z * orientation.z +
                                orientation.w * orientation.w);
  if (std::abs(norm - 1.0) > 1e-6) {
    reason = std::string{role} + " orientation must be normalized";
    return false;
  }
  for (const double value : pose.covariance) {
    if (!finite(value)) {
      reason = std::string{role} + " covariance must be finite";
      return false;
    }
  }
  return true;
}

// Legality and handshake checks for the localization pose channel. Pure:
// all streaming/watermark state needed to decide acceptance is passed in, so
// the function is directly testable and does not mutate the source. Mirrors,
// for this channel, the frame_v1 rules enforced by ProviderSessionGate::acceptFrame
// (contract minor, handshake, identity, session, revision) without calling or
// modifying that method. localization_sequence carries its own independent
// strictly-monotonic watermark, separate from the frame and odometry
// watermarks. Returns false with a human-readable reason when the message
// must not be dispatched.
bool legalLocalization(
    const slam_interfaces::msg::ProviderLocalizationPoseV1& message,
    const ProviderSessionGate::HandshakeState& session,
    const std::optional<std::uint64_t>& last_localization_sequence,
    std::string& reason) {
  if (message.contract_minor > session.contract_minor) {
    reason = "localization contract_minor is newer than supported";
    return false;
  }
  if (!session.configured) {
    reason = "gate is not configured";
    return false;
  }
  if (!session.established) {
    reason = "no provider status handshake yet";
    return false;
  }
  if (message.provider_id != session.provider_id ||
      message.provider_instance != session.provider_instance) {
    reason = "provider identity does not match the handshake";
    return false;
  }
  if (message.session_id != session.session_id) {
    reason = "session does not match the handshake";
    return false;
  }
  if (message.stream_revision < session.stream_revision) {
    reason = "localization stream revision is stale";
    return false;
  }
  if (message.stream_revision > session.stream_revision) {
    reason =
        "localization stream revision exceeds the handshaked revision; "
        "awaiting a status handshake";
    return false;
  }
  if (!legalLocalizationFrame(message.map_frame, "map_frame", reason) ||
      !legalLocalizationFrame(message.odom_frame, "odom_frame", reason) ||
      !legalLocalizationFrame(message.base_frame, "base_frame", reason)) {
    return false;
  }
  if (message.map_frame == message.odom_frame ||
      message.map_frame == message.base_frame ||
      message.odom_frame == message.base_frame) {
    reason = "map, odom, and base frames must be pairwise distinct";
    return false;
  }
  if (odometryStampNs(message.measurement_stamp) == 0) {
    reason = "localization measurement stamp is invalid";
    return false;
  }
  if (!legalLocalizationPose(message.map_pose, "map_pose", reason) ||
      !legalLocalizationPose(message.odom_pose, "odom_pose", reason)) {
    return false;
  }
  // Independent strictly-monotonic localization watermark. A reset (see
  // resetSession) or a brand-new stream re-baselines it, so an arbitrary
  // first sequence is always accepted. Once set, equal or older sequences
  // are rejected. Storing the last observed value (not +1) keeps UINT64_MAX
  // safe: after it no larger sequence exists and every later message rejects.
  if (last_localization_sequence.has_value() &&
      message.localization_sequence <= *last_localization_sequence) {
    reason = "localization_sequence is not strictly increasing";
    return false;
  }
  return true;
}

template <typename T>
Status readOptional(const ParameterMap& parameters, const char* name,
                    T& destination) {
  const auto found = parameters.find(name);
  if (found == parameters.end()) return Status::okStatus();
  const auto* value = std::get_if<T>(&found->second);
  if (value == nullptr) {
    return sourceError(ErrorCode::InvalidConfig, "configure",
                       std::string{name} + " has the wrong type");
  }
  destination = *value;
  return Status::okStatus();
}

std::string topicUnderNamespace(const std::string& provider_namespace,
                                const char* name) {
  std::string base = provider_namespace;
  if (base.empty()) base = "/";
  if (base.front() != '/') base.insert(base.begin(), '/');
  while (base.size() > 1U && base.back() == '/') base.pop_back();
  if (base == "/") return std::string{"/"} + name;
  return base + "/" + name;
}

}  // namespace

struct RemoteProviderSource::Impl {
  mutable std::mutex mutex;
  rclcpp_lifecycle::LifecycleNode* node = nullptr;
  FrameCallback callback;
  OdometryCallback odometry_callback;
  LocalizationCallback localization_callback;
  ProviderSessionGate gate;
  ProviderSessionConfig gate_config;
  Pose3D T_base_cloud;
  std::optional<Eigen::Vector3d> observation_origin;
  std::string frame_topic = "/slam_provider/frame_v1";
  std::string status_topic = "/slam_provider/runtime_status_v1";
  std::string odometry_topic = "/slam_provider/odometry";
  std::string localization_topic = "/slam_provider/localization_pose_v1";
  bool configured = false;
  bool active = false;
  std::uint64_t odometry_messages = 0;
  // Timestamp (ns) of the last odometry message dispatched to the
  // odometry callback; 0 before the first dispatch. Only strictly
  // increasing timestamps are dispatched.
  TimestampNs last_odometry_stamp_ns = 0;
  std::uint64_t localization_messages = 0;
  // Last localization_sequence dispatched to the localization callback.
  // An independent per-stream monotonically-monotonic watermark, separate
  // from the frame and odometry watermarks, plus the handshaked session and
  // revision that the watermark belongs to. When a next message observes a
  // handshake whose session or revision differs, the stream is considered
  // fresh and the watermark is re-baselined (a new stream may legitimately
  // restart its sequence). resetSession() clears it explicitly.
  std::optional<std::uint64_t> last_localization_sequence;
  std::string watermark_session_id;
  std::uint64_t watermark_revision = 0;
  ModuleHealth module_health;
  rclcpp::Subscription<slam_interfaces::msg::ProviderFrameV1>::SharedPtr
      frame_subscription;
  rclcpp::Subscription<slam_interfaces::msg::ProviderRuntimeStatusV1>::SharedPtr
      status_subscription;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      odometry_subscription;
  rclcpp::Subscription<slam_interfaces::msg::ProviderLocalizationPoseV1>::
      SharedPtr localization_subscription;

  static TimestampNs steadyNowNs() {
    return std::chrono::steady_clock::now().time_since_epoch().count();
  }

  void handleFrame(const slam_interfaces::msg::ProviderFrameV1& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active || !callback) return;
    auto converted = gate.acceptFrame(message, steadyNowNs());
    if (!converted.ok()) {
      module_health.state = HealthState::Degraded;
      module_health.last_error = converted.status.code;
      module_health.message = converted.status.message;
      module_health.updated_at_ns = steadyNowNs();
      return;
    }
    if (module_health.state != HealthState::Healthy) {
      module_health = ModuleHealth{};
    }
    converted.value->observation_origin = observation_origin;
    callback(std::move(*converted.value));
  }

  void handleStatus(
      const slam_interfaces::msg::ProviderRuntimeStatusV1& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active) return;
    gate.acceptStatus(message, steadyNowNs());
  }

  // Validates and dispatches canonical odometry. Invoked from the DDS
  // subscription and from injectOdometry (test seam). Returns a Status so
  // callers and tests can observe why a message was not dispatched.
  Status handleOdometry(const nav_msgs::msg::Odometry& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active) {
      return sourceError(ErrorCode::InvalidState, "odometry",
                         "source is not active");
    }
    ++odometry_messages;
    if (!odometry_callback) {
      // Telemetry-only consumption: count but never dispatch.
      return Status::okStatus();
    }
    std::string reason;
    if (!legalCanonicalOdometry(message, reason)) {
      return sourceError(ErrorCode::InvalidData, "odometry", reason);
    }
    const TimestampNs stamp_ns = odometryStampNs(message.header.stamp);
    if (last_odometry_stamp_ns != 0 && stamp_ns <= last_odometry_stamp_ns) {
      return sourceError(ErrorCode::InvalidData, "odometry",
                         "timestamp is not strictly increasing");
    }
    last_odometry_stamp_ns = stamp_ns;
    odometry_callback(message);
    return Status::okStatus();
  }

  // Validates and dispatches a localization pose. Invoked from the DDS
  // subscription and from injectLocalizationPose (test seam). Returns a
  // Status so callers and tests can observe why a message was not dispatched.
  Status handleLocalization(
      const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active) {
      return sourceError(ErrorCode::InvalidState, "localization",
                         "source is not active");
    }
    ++localization_messages;
    if (!localization_callback) {
      // Telemetry-only consumption: count but never dispatch.
      return Status::okStatus();
    }
    const ProviderSessionGate::HandshakeState session = gate.handshakeState();
    // A fresh stream (handshake session or revision changed since the current
    // watermark was established) re-baselines the independent localization
    // watermark, so a new stream may restart its sequence.
    if (session.established &&
        (session.session_id != watermark_session_id ||
         session.stream_revision != watermark_revision)) {
      last_localization_sequence.reset();
      watermark_session_id = session.session_id;
      watermark_revision = session.stream_revision;
    }
    std::string reason;
    if (!legalLocalization(message, session, last_localization_sequence,
                           reason)) {
      return sourceError(ErrorCode::InvalidData, "localization", reason);
    }
    last_localization_sequence = message.localization_sequence;
    localization_callback(message);
    return Status::okStatus();
  }
};

RemoteProviderSource::RemoteProviderSource()
    : impl_(std::make_unique<Impl>()) {}

RemoteProviderSource::~RemoteProviderSource() = default;

std::uint32_t RemoteProviderSource::apiVersion() const {
  return kPluginApiVersion;
}

Status RemoteProviderSource::attachNode(rclcpp_lifecycle::LifecycleNode& node) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active || (impl_->node != nullptr && impl_->node != &node)) {
    return sourceError(ErrorCode::InvalidState, "attachNode",
                       "source is active or attached to another node");
  }
  impl_->node = &node;
  return Status::okStatus();
}

Status RemoteProviderSource::detachNode() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return sourceError(ErrorCode::InvalidState, "detachNode",
                       "cannot detach an active source");
  }
  if (impl_->node == nullptr) {
    return sourceError(ErrorCode::InvalidState, "detachNode",
                       "source is not attached");
  }
  impl_->frame_subscription.reset();
  impl_->status_subscription.reset();
  impl_->odometry_subscription.reset();
  impl_->localization_subscription.reset();
  impl_->node = nullptr;
  return Status::okStatus();
}

Status RemoteProviderSource::setFrameCallback(FrameCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return sourceError(ErrorCode::InvalidState, "setFrameCallback",
                       "cannot replace the callback while active");
  }
  impl_->callback = std::move(callback);
  return Status::okStatus();
}

Status RemoteProviderSource::setOdometryCallback(
    OdometryCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return sourceError(ErrorCode::InvalidState, "setOdometryCallback",
                       "cannot replace the callback while active");
  }
  impl_->odometry_callback = std::move(callback);
  return Status::okStatus();
}

Status RemoteProviderSource::setLocalizationCallback(
    LocalizationCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return sourceError(ErrorCode::InvalidState, "setLocalizationCallback",
                       "cannot replace the callback while active");
  }
  impl_->localization_callback = std::move(callback);
  return Status::okStatus();
}

Pose3D RemoteProviderSource::baseToCloud() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->T_base_cloud;
}

Status RemoteProviderSource::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active || impl_->node == nullptr) {
    return sourceError(ErrorCode::InvalidState, "configure",
                       "source must be attached and inactive");
  }

  std::string provider_namespace = "slam_provider";
  ProviderSessionConfig gate_candidate;
  std::int64_t heartbeat_timeout_ms = 2000;
  for (const auto& status :
       {readOptional(parameters, "provider_namespace", provider_namespace),
        readOptional(parameters, "provider_id", gate_candidate.provider_id),
        readOptional(parameters, "provider_instance",
                     gate_candidate.provider_instance),
        readOptional(parameters, "session_id", gate_candidate.session_id),
        readOptional(parameters, "heartbeat_timeout_ms",
                     heartbeat_timeout_ms)}) {
    if (!status.isOk()) return status;
  }
  if (heartbeat_timeout_ms < 1 ||
      heartbeat_timeout_ms >
          std::numeric_limits<TimestampNs>::max() / 1'000'000LL) {
    return sourceError(ErrorCode::InvalidConfig, "configure",
                       "heartbeat_timeout_ms is out of range");
  }
  gate_candidate.heartbeat_timeout_ns = heartbeat_timeout_ms * 1'000'000LL;
  if (Status status = impl_->gate.configure(gate_candidate); !status.isOk()) {
    return status;
  }

  std::vector<double> extrinsic{0,0,0,0,0,0,1};
  const auto extrinsic_status = readOptional(parameters, "t_base_cloud", extrinsic);
  if (!extrinsic_status.isOk()) return extrinsic_status;
  const auto parsed = parseRigidTransform(extrinsic, "t_base_cloud");
  if (!parsed.ok()) return parsed.status;
  std::vector<double> origin_values;
  const auto origin_status = readOptional(parameters, "observation_origin_in_cloud", origin_values);
  if (!origin_status.isOk()) return origin_status;
  const auto origin = parseObservationOrigin(origin_values);
  if (!origin.ok()) return origin.status;
  impl_->observation_origin = *origin.value;
  impl_->T_base_cloud = *parsed.value;
  impl_->gate_config = std::move(gate_candidate);
  impl_->frame_topic = topicUnderNamespace(provider_namespace, "frame_v1");
  impl_->status_topic =
      topicUnderNamespace(provider_namespace, "runtime_status_v1");
  impl_->odometry_topic = topicUnderNamespace(provider_namespace, "odometry");
  impl_->localization_topic =
      topicUnderNamespace(provider_namespace, "localization_pose_v1");
  impl_->configured = true;
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status RemoteProviderSource::resetSession() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return sourceError(ErrorCode::InvalidState, "resetSession",
                       "source must be configured and inactive");
  }
  impl_->gate.reset();
  impl_->odometry_messages = 0;
  impl_->last_odometry_stamp_ns = 0;
  impl_->localization_messages = 0;
  impl_->last_localization_sequence.reset();
  impl_->watermark_session_id.clear();
  impl_->watermark_revision = 0;
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status RemoteProviderSource::start() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active || impl_->node == nullptr) {
    return sourceError(ErrorCode::InvalidState, "start",
                       "source cannot be started in its current state");
  }
  try {
    impl_->frame_subscription =
        impl_->node->create_subscription<slam_interfaces::msg::ProviderFrameV1>(
            impl_->frame_topic, frameQos(),
            [this](const slam_interfaces::msg::ProviderFrameV1& message) {
              impl_->handleFrame(message);
            });
    impl_->status_subscription = impl_->node->create_subscription<
        slam_interfaces::msg::ProviderRuntimeStatusV1>(
        impl_->status_topic, statusQos(),
        [this](const slam_interfaces::msg::ProviderRuntimeStatusV1& message) {
          impl_->handleStatus(message);
        });
    impl_->odometry_subscription =
        impl_->node->create_subscription<nav_msgs::msg::Odometry>(
            impl_->odometry_topic, odometryQos(),
            [this](const nav_msgs::msg::Odometry& message) {
              static_cast<void>(impl_->handleOdometry(message));
            });
    impl_->localization_subscription = impl_->node->create_subscription<
        slam_interfaces::msg::ProviderLocalizationPoseV1>(
        impl_->localization_topic, localizationQos(),
        [this](const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
          static_cast<void>(impl_->handleLocalization(message));
        });
    impl_->active = true;
    return Status::okStatus();
  } catch (const std::exception& exception) {
    impl_->frame_subscription.reset();
    impl_->status_subscription.reset();
    impl_->odometry_subscription.reset();
    impl_->localization_subscription.reset();
    return sourceError(ErrorCode::DependencyFailure, "start", exception.what());
  }
}

Status RemoteProviderSource::stop() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return sourceError(ErrorCode::InvalidState, "stop",
                       "source is not active");
  }
  impl_->active = false;
  impl_->frame_subscription.reset();
  impl_->status_subscription.reset();
  impl_->odometry_subscription.reset();
  impl_->localization_subscription.reset();
  return Status::okStatus();
}

ModuleHealth RemoteProviderSource::health() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  ModuleHealth result = impl_->gate.health(Impl::steadyNowNs());
  if (result.state == HealthState::Healthy &&
      impl_->module_health.state != HealthState::Healthy) {
    result.state = impl_->module_health.state;
    result.last_error = impl_->module_health.last_error;
    result.message = impl_->module_health.message;
    result.updated_at_ns = impl_->module_health.updated_at_ns;
  }
  return result;
}

ProviderSessionMetrics RemoteProviderSource::metrics() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->gate.metrics();
}

std::uint64_t RemoteProviderSource::odometryMessages() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->odometry_messages;
}

std::uint64_t RemoteProviderSource::localizationMessages() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->localization_messages;
}

Status RemoteProviderSource::injectOdometry(
    const nav_msgs::msg::Odometry& message) {
  return impl_->handleOdometry(message);
}

Status RemoteProviderSource::injectLocalizationPose(
    const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
  return impl_->handleLocalization(message);
}

rclcpp::QoS RemoteProviderSource::frameQos() {
  return rclcpp::QoS{rclcpp::KeepLast{4}}.reliable().durability_volatile();
}

rclcpp::QoS RemoteProviderSource::statusQos() {
  return rclcpp::QoS{rclcpp::KeepLast{1}}.reliable().transient_local();
}

rclcpp::QoS RemoteProviderSource::odometryQos() {
  return rclcpp::QoS{rclcpp::KeepLast{5}}.best_effort().durability_volatile();
}

// The localization pose channel is delivered like frame_v1: reliable and
// volatile. Localization poses are the current best estimate and any missed
// pose is superseded by the next one, so a volatile subscription is safe and
// consistent with frame_v1's delivery semantics.
rclcpp::QoS RemoteProviderSource::localizationQos() {
  return rclcpp::QoS{rclcpp::KeepLast{4}}.reliable().durability_volatile();
}

}  // namespace zkyd::provider_source

PLUGINLIB_EXPORT_CLASS(zkyd::provider_source::RemoteProviderSource,
                       zkyd::LmrSourcePlugin)
