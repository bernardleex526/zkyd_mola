#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "zkyd_mola/core/status.hpp"

namespace zkyd::slam_node {

enum class OperatingMode { Mapping, Localization, Validation };

struct ProviderDescription {
  std::string id;
  std::int64_t version_major = 0;
  std::int64_t version_minor = 0;
};

// ---------------------------------------------------------------------------
// Contract versioning.
//
// The provider contract is versioned at compile time. Contract V1 freezes the
// field shape of slam_interfaces/ProviderInfo and GetProviderInfo. Semantic
// additions are allowed on V1: new capability names and new mode/health
// constants may be added without bumping the version. Any change to the field
// shape (added, removed, or re-typed fields) requires a new V2 interface and
// a bump of kContractMajor; consumers must switch to the V2 interface rather
// than mutating V1.
// ---------------------------------------------------------------------------
inline constexpr std::uint32_t kContractMajor = 1;
inline constexpr std::uint32_t kContractMinor = 0;

// Canonical capability names. Must stay in sync with the constants declared
// in slam_interfaces/msg/ProviderInfo.msg.
inline constexpr const char* kCapabilityPose = "pose";
inline constexpr const char* kCapabilityOdometry = "odometry";
inline constexpr const char* kCapabilityMapOutput = "map_output";
inline constexpr const char* kCapabilitySaveMap = "save_map";
inline constexpr const char* kCapabilityLoadMap = "load_map";
inline constexpr const char* kCapabilitySessionReset = "session_reset";
inline constexpr const char* kCapabilityHealth = "health";
inline constexpr const char* kCapabilityLocalizationPose = "localization_pose";
// Profile capability: the runtime exercises pose output and health reporting
// as a smoke check. It is NOT a full bag-validation gate and must not be
// advertised as one.
inline constexpr const char* kCapabilityValidationProfilePoseHealthSmoke =
    "validation_profile:pose_health_smoke";

// Facts about the runtime from which the effective capability snapshot is
// derived: successfully assembled plugin roles plus the outputs and service
// endpoints the node has registered. Capabilities are never declared freely
// by parameters, so the snapshot always reflects what is actually running.
struct CapabilityDerivationInput {
  bool source = false;
  bool backend = false;
  bool global_map = false;
  bool projection = false;
  bool pose_odometry_output = false;
  bool save_map_endpoint = false;
  bool load_map_endpoint = false;
  bool reset_session_endpoint = false;
  bool diagnostics = false;
  // Set only when the runtime actually injects a loaded map into a
  // localization component. Not implemented yet, so slam_node always
  // derives this false and localization fail-closes at the gate.
  bool localization_pose = false;
};

struct CapabilitySnapshot {
  std::vector<std::string> capabilities;
};

// Derives the normalized capability snapshot from runtime facts:
// - pose/odometry: source + backend + pose/odometry outputs
// - map_output: global_map + projection
// - save_map: SaveMap endpoint + map-formable roles (global_map + projection)
// - load_map: LoadMap endpoint (loading alone does not localize)
// - session_reset: ResetSession endpoint
// - health: diagnostics output
// - localization_pose: only when CapabilityDerivationInput::localization_pose
// - validation_profile:pose_health_smoke: pose + health both present
CapabilitySnapshot deriveCapabilitySnapshot(
    const CapabilityDerivationInput& input);

// Trims whitespace, drops empty entries, de-duplicates, and sorts so that
// capability sets compare deterministically regardless of declaration order.
std::vector<std::string> normalizeCapabilities(
    const std::vector<std::string>& capabilities);

// The capabilities every running mode requires (normalized strings):
// mapping: pose, map_output, save_map
// localization: localization_pose, load_map
// validation: pose, health, validation_profile:pose_health_smoke
std::vector<std::string> requiredCapabilitiesFor(OperatingMode mode);

// Ok when `capabilities` covers the requirements of `mode`; otherwise an
// InvalidConfig status whose message names the missing capabilities.
Status validateCapabilities(OperatingMode mode,
                            const std::vector<std::string>& capabilities);

std::string operatingModeName(OperatingMode mode);

}  // namespace zkyd::slam_node
