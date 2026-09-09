#pragma once

#include "zkyd_mola/core/parameters.hpp"
#include "zkyd_mola/core/types.hpp"

#include <cstdint>
#include <vector>

namespace zkyd {

inline constexpr std::uint32_t kPluginApiVersion = 2;

enum class HealthState { Healthy, Degraded, Error };

struct ModuleHealth {
  HealthState state = HealthState::Healthy;
  TimestampNs updated_at_ns = 0;
  ErrorCode last_error = ErrorCode::Ok;
  std::string message;
};

class PluginBase {
 public:
  virtual ~PluginBase() = default;
  virtual std::uint32_t apiVersion() const = 0;
  virtual Status configure(const ParameterMap& parameters) = 0;
  virtual Status resetSession() = 0;
  virtual Status start() = 0;
  virtual Status stop() = 0;
  virtual ModuleHealth health() const = 0;
};

class LoopDetectorPlugin : public PluginBase {
 public:
  virtual Status addFrame(const LocalMapFrame& frame) = 0;
  virtual Result<std::vector<LoopCandidate>> detect(
      const LocalMapFrame& frame) = 0;
};

class RegistrationPlugin : public PluginBase {
 public:
  virtual Result<RegistrationResult> align(
      const LocalMapFrame& current, const LocalSubmap& candidate,
      const Pose3D& initial_guess) = 0;
};

class BackendPlugin : public PluginBase {
 public:
  virtual Status addKeyframe(const LocalMapFrame& frame) = 0;
  virtual Status addConstraint(const RelativeConstraint& constraint) = 0;
  virtual Result<TrajectoryRevision> optimize() = 0;
};

class GlobalMapPlugin : public PluginBase {
 public:
  virtual Result<MapRevision> rebuild(
      const std::vector<LocalMapFrame>& frames,
      const TrajectoryRevision& trajectory) = 0;
};

class MapProjectionPlugin : public PluginBase {
 public:
  virtual Result<OccupancyGrid2D> project(const MapRevision& map) = 0;
};

}  // namespace zkyd
