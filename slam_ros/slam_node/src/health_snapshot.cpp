#include "zkyd_mola/slam_node/health_snapshot.hpp"

#include <algorithm>
#include <lifecycle_msgs/msg/state.hpp>

namespace zkyd::slam_node {
namespace {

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

std::uint8_t asSnapshotState(int rank) {
  return static_cast<std::uint8_t>(std::clamp(rank, 0, 2));
}

}  // namespace

HealthSnapshot computeHealthSnapshot(const HealthSnapshotInput& input) {
  HealthSnapshot result;

  // Lifecycle dominates: a provider that is not ACTIVE cannot serve
  // consumers, regardless of plugin health.
  if (input.lifecycle_state == lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED) {
    result.state = 2;
    result.message = "SLAM provider is finalized";
    return result;
  }
  if (input.lifecycle_state !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    result.state = 1;
    if (input.lifecycle_state ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      result.message = "SLAM provider is configured but inactive";
    } else {
      result.message = "SLAM provider is unconfigured";
    }
    return result;
  }

  int rank = healthRank(input.source_health.state);
  for (const HealthState health :
       {input.engine_metrics.detector_health,
        input.engine_metrics.registration_health,
        input.engine_metrics.backend_health,
        input.engine_metrics.global_map_health,
        input.engine_metrics.projection_health}) {
    rank = std::max(rank, healthRank(health));
  }
  if (!input.engine_metrics.last_error.isOk()) rank = std::max(rank, 1);
  if (!input.tf_available) rank = std::max(rank, 1);

  result.state = asSnapshotState(rank);
  if (!input.engine_metrics.last_error.isOk()) {
    result.message = input.engine_metrics.last_error.message;
  } else if (rank >= 2) {
    result.message = "SLAM has an error";
  } else if (!input.tf_available) {
    result.message = "map to odom TF is not available";
  } else if (rank == 1) {
    result.message = "SLAM is degraded";
  } else {
    result.message = "SLAM is healthy";
  }
  return result;
}

}  // namespace zkyd::slam_node
