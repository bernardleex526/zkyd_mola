#pragma once

#include <cstdint>
#include <string>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/engine/metrics.hpp"

namespace zkyd::slam_node {

// ---------------------------------------------------------------------------
// Unified runtime health snapshot (phase 2C).
//
// A single pure function folds the runtime facts that every health consumer
// cares about -- lifecycle state, source/engine plugin health, and TF
// availability -- into one verdict. /slam/status + /diagnostics
// (DiagnosticsPublisher) and /slam/provider_info (handleGetProviderInfo)
// must all derive from this snapshot so the three exits can never disagree.
// ---------------------------------------------------------------------------

struct HealthSnapshotInput {
  // lifecycle_msgs/msg/State primary state id (UNCONFIGURED=0, INACTIVE=1,
  // ACTIVE=2, FINALIZED=3, ...).
  std::uint8_t lifecycle_state = 0;
  ModuleHealth source_health;
  EngineMetrics engine_metrics;
  // True once the canonical map -> odom TF has been broadcast.
  bool tf_available = false;
};

struct HealthSnapshot {
  // 0 = healthy, 1 = degraded, 2 = error. Matches the
  // slam_interfaces ProviderInfo HEALTH_* constants and the integer rank
  // used by SystemStatus.health and DiagnosticStatus level.
  std::uint8_t state = 1;
  std::string message;
};

// Folds the input into the single health verdict:
//  - FINALIZED lifecycle is always an error; anything not ACTIVE is
//    degraded (message names the lifecycle state).
//  - While ACTIVE the worst of source health, engine plugin health, and a
//    missing map -> odom TF drives the verdict; the engine's last error
//    message, when present, is reported verbatim.
HealthSnapshot computeHealthSnapshot(const HealthSnapshotInput& input);

}  // namespace zkyd::slam_node
