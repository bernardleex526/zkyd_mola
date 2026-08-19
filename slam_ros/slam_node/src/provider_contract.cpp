#include "zkyd_mola/slam_node/provider_contract.hpp"

#include <algorithm>
#include <cctype>
#include <set>
#include <sstream>

namespace zkyd::slam_node {
namespace {

std::string trim(std::string value) {
  const auto is_space = [](unsigned char character) {
    return std::isspace(character) != 0;
  };
  value.erase(value.begin(),
              std::find_if_not(value.begin(), value.end(), is_space));
  value.erase(std::find_if_not(value.rbegin(), value.rend(), is_space).base(),
              value.end());
  return value;
}

std::string join(const std::vector<std::string>& items) {
  std::ostringstream joined;
  for (std::size_t index = 0; index < items.size(); ++index) {
    if (index != 0) joined << ", ";
    joined << items[index];
  }
  return joined.str();
}

}  // namespace

CapabilitySnapshot deriveCapabilitySnapshot(
    const CapabilityDerivationInput& input) {
  std::set<std::string> capabilities;
  const bool has_pose =
      input.source && input.backend && input.pose_odometry_output;
  const bool has_health = input.diagnostics;
  if (has_pose) {
    capabilities.insert(kCapabilityPose);
    capabilities.insert(kCapabilityOdometry);
  }
  if (input.global_map && input.projection) {
    capabilities.insert(kCapabilityMapOutput);
  }
  if (input.save_map_endpoint && input.global_map && input.projection) {
    capabilities.insert(kCapabilitySaveMap);
  }
  if (input.load_map_endpoint) {
    capabilities.insert(kCapabilityLoadMap);
  }
  if (input.reset_session_endpoint) {
    capabilities.insert(kCapabilitySessionReset);
  }
  if (has_health) {
    capabilities.insert(kCapabilityHealth);
  }
  if (has_pose && has_health) {
    capabilities.insert(kCapabilityValidationProfilePoseHealthSmoke);
  }
  if (input.localization_pose) {
    capabilities.insert(kCapabilityLocalizationPose);
  }
  return CapabilitySnapshot{{capabilities.begin(), capabilities.end()}};
}

std::vector<std::string> normalizeCapabilities(
    const std::vector<std::string>& capabilities) {
  std::set<std::string> unique;
  for (const std::string& capability : capabilities) {
    const std::string normalized = trim(capability);
    if (!normalized.empty()) unique.insert(normalized);
  }
  return {unique.begin(), unique.end()};
}

std::vector<std::string> requiredCapabilitiesFor(OperatingMode mode) {
  switch (mode) {
    case OperatingMode::Mapping:
      return {kCapabilityPose, kCapabilityMapOutput, kCapabilitySaveMap};
    case OperatingMode::Localization:
      // Localization must prove it can localize against a loaded map; map
      // loading alone does not localize, so localization_pose is required.
      return {kCapabilityLocalizationPose, kCapabilityLoadMap};
    case OperatingMode::Validation:
      // Smoke profile: pose output and health reporting, and the runtime
      // must declare the corresponding profile capability.
      return {kCapabilityPose, kCapabilityHealth,
              kCapabilityValidationProfilePoseHealthSmoke};
  }
  return {};
}

Status validateCapabilities(OperatingMode mode,
                            const std::vector<std::string>& capabilities) {
  const std::vector<std::string> available = normalizeCapabilities(capabilities);
  std::vector<std::string> missing;
  for (const std::string& required : requiredCapabilitiesFor(mode)) {
    if (!std::binary_search(available.begin(), available.end(), required)) {
      missing.push_back(required);
    }
  }
  if (missing.empty()) return Status::okStatus();
  std::ostringstream message;
  message << "provider is missing required capabilities for "
          << operatingModeName(mode) << " mode: " << join(missing)
          << "; declared capabilities: "
          << (available.empty() ? "none" : join(available));
  return Status::error(ErrorCode::InvalidConfig, "provider",
                       "validateCapabilities", message.str());
}

std::string operatingModeName(OperatingMode mode) {
  switch (mode) {
    case OperatingMode::Mapping:
      return "mapping";
    case OperatingMode::Localization:
      return "localization";
    case OperatingMode::Validation:
      return "validation";
  }
  return "unknown";
}

}  // namespace zkyd::slam_node
