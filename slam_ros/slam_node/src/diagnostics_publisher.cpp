#include "zkyd_mola/slam_node/diagnostics_publisher.hpp"

#include <algorithm>
#include <array>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <string>
#include <utility>

namespace zkyd::slam_node {
namespace {

Status stateError(const char* operation, const char* message) {
  return Status::error(ErrorCode::InvalidState, "diagnostics_publisher",
                       operation, message);
}

int healthRank(HealthState health) {
  switch (health) {
    case HealthState::Healthy:
      return 0;
    case HealthState::Degraded:
      return 1;
    case HealthState::Error:
      return 2;
  }
  return 2;
}

void addValue(diagnostic_msgs::msg::DiagnosticStatus& status, std::string key,
              std::string value) {
  diagnostic_msgs::msg::KeyValue item;
  item.key = std::move(key);
  item.value = std::move(value);
  status.values.push_back(std::move(item));
}

std::string healthMessage(int rank, const Status& last_error,
                          bool tf_available) {
  if (!last_error.isOk()) return last_error.message;
  if (rank >= 2) return "SLAM has an error";
  if (!tf_available) return "map to odom TF is not available";
  if (rank == 1) return "SLAM is degraded";
  return "SLAM is healthy";
}

}  // namespace

DiagnosticsPublisher::DiagnosticsPublisher(
    rclcpp_lifecycle::LifecycleNode& node) {
  diagnostics_ = node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10).reliable().durability_volatile());
  status_ = node.create_publisher<slam_interfaces::msg::SystemStatus>(
      "/slam/status", rclcpp::QoS(1).reliable().transient_local());
}

Status DiagnosticsPublisher::activate() {
  if (active_) {
    return stateError("activate", "diagnostics publishers are already active");
  }
  diagnostics_->on_activate();
  status_->on_activate();
  active_ = true;
  return Status::okStatus();
}

Status DiagnosticsPublisher::deactivate() {
  if (!active_) {
    return stateError("deactivate", "diagnostics publishers are not active");
  }
  status_->on_deactivate();
  diagnostics_->on_deactivate();
  active_ = false;
  return Status::okStatus();
}

Status DiagnosticsPublisher::publish(const DiagnosticsInput& input,
                                     const rclcpp::Time& publication_time) {
  if (!active_) return stateError("publish", "diagnostics are not active");
  if (publication_time.nanoseconds() <= 0 || input.frames.map.empty()) {
    return Status::error(ErrorCode::InvalidData, "diagnostics_publisher",
                         "publish", "timestamp or map frame is invalid");
  }

  const EngineMetrics& metrics = input.snapshot.metrics;
  int rank = healthRank(input.source_health.state);
  for (const HealthState health :
       {metrics.detector_health, metrics.registration_health,
        metrics.backend_health, metrics.global_map_health,
        metrics.projection_health}) {
    rank = std::max(rank, healthRank(health));
  }
  if (!metrics.last_error.isOk()) rank = std::max(rank, 1);
  if (!input.tf_available) rank = std::max(rank, 1);
  const std::string message =
      healthMessage(rank, metrics.last_error, input.tf_available);

  slam_interfaces::msg::SystemStatus system;
  system.header.frame_id = input.frames.map;
  system.header.stamp = publication_time;
  system.mode = input.mode;
  system.lifecycle_state = input.lifecycle_state;
  system.trajectory_revision = input.snapshot.session_state.trajectory_revision;
  system.map_revision = input.snapshot.session_state.map_revision;
  system.health = static_cast<std::uint8_t>(rank);
  system.health_message = message;
  system.accepted_frames = input.snapshot.session_state.accepted_frames;
  system.late_frame_dropped = input.snapshot.session_state.late_frame_dropped;
  system.duplicate_frames_rejected =
      input.snapshot.session_state.duplicate_frames_rejected;
  system.loop_query_dropped = metrics.loop_query_dropped;
  system.loop_candidates = metrics.loop_candidates;
  system.loop_registration_rejected = metrics.loop_registration_rejected;
  system.loop_constraints = input.snapshot.session_state.loop_constraints;
  system.source_plugin_class_id = input.plugin_class_ids.source;
  system.detector_plugin_class_id = input.plugin_class_ids.detector;
  system.registration_plugin_class_id = input.plugin_class_ids.registration;
  system.backend_plugin_class_id = input.plugin_class_ids.backend;
  system.global_map_plugin_class_id = input.plugin_class_ids.global_map;
  system.projection_plugin_class_id = input.plugin_class_ids.projection;
  status_->publish(system);

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header = system.header;
  diagnostic_msgs::msg::DiagnosticStatus summary;
  summary.name = "zkyd_mola/slam_node";
  summary.hardware_id = "zkyd_mola";
  summary.level = rank == 0   ? diagnostic_msgs::msg::DiagnosticStatus::OK
                  : rank == 1 ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                              : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  summary.message = message;
  addValue(summary, "trajectory_revision",
           std::to_string(system.trajectory_revision));
  addValue(summary, "map_revision", std::to_string(system.map_revision));
  addValue(summary, "accepted_frames", std::to_string(system.accepted_frames));
  addValue(summary, "late_frame_dropped",
           std::to_string(system.late_frame_dropped));
  addValue(summary, "duplicate_frames_rejected",
           std::to_string(system.duplicate_frames_rejected));
  addValue(summary, "loop_queue_depth",
           std::to_string(metrics.loop_queue_depth));
  addValue(summary, "backend_queue_depth",
           std::to_string(metrics.backend_queue_depth));
  addValue(summary, "map_queue_depth", std::to_string(metrics.map_queue_depth));
  addValue(summary, "loop_query_dropped",
           std::to_string(system.loop_query_dropped));
  addValue(summary, "loop_candidates", std::to_string(system.loop_candidates));
  addValue(summary, "loop_registration_rejected",
           std::to_string(system.loop_registration_rejected));
  addValue(summary, "loop_constraints",
           std::to_string(system.loop_constraints));
  addValue(summary, "tf_available", input.tf_available ? "true" : "false");
  addValue(summary, "tf_age_ms", std::to_string(input.tf_age_ms));
  addValue(summary, "last_error_code",
           std::to_string(static_cast<int>(metrics.last_error.code)));
  addValue(summary, "source_plugin", input.plugin_class_ids.source);
  addValue(summary, "detector_plugin", input.plugin_class_ids.detector);
  addValue(summary, "registration_plugin", input.plugin_class_ids.registration);
  addValue(summary, "backend_plugin", input.plugin_class_ids.backend);
  addValue(summary, "global_map_plugin", input.plugin_class_ids.global_map);
  addValue(summary, "projection_plugin", input.plugin_class_ids.projection);
  array.status.push_back(std::move(summary));
  diagnostics_->publish(array);
  return Status::okStatus();
}

}  // namespace zkyd::slam_node
