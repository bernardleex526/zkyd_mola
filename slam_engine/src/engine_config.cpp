#include "zkyd_mola/engine/engine_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <string>

namespace zkyd {
namespace {

Status invalidConfig(std::string message) {
  return Status::error(ErrorCode::InvalidConfig, "engine", "loadEngineConfig",
                       std::move(message));
}

template <typename T>
void readIfPresent(const YAML::Node& node, const char* key, T& destination) {
  if (node[key]) {
    destination = node[key].as<T>();
  }
}

}  // namespace

Status validateEngineConfig(const EngineConfig& config) {
  if (config.max_lateness_ns < 0) {
    return invalidConfig("max_lateness_ms must be non-negative");
  }
  if (config.loop_queue_capacity == 0 || config.backend_queue_capacity == 0 ||
      config.map_queue_capacity == 0) {
    return invalidConfig("queue capacities must be positive");
  }
  if (config.plugin_deadline_ms <= 0) {
    return invalidConfig("plugin_deadline_ms must be positive");
  }
  if (!std::isfinite(config.loop_max_fitness) ||
      config.loop_max_fitness < 0.0 ||
      !std::isfinite(config.loop_min_overlap) ||
      config.loop_min_overlap < 0.0 || config.loop_min_overlap > 1.0 ||
      !std::isfinite(config.loop_max_translation_deviation_m) ||
      config.loop_max_translation_deviation_m <= 0.0 ||
      !std::isfinite(config.loop_max_rotation_deviation_rad) ||
      config.loop_max_rotation_deviation_rad <= 0.0) {
    return invalidConfig("loop registration thresholds are invalid");
  }
  return Status::okStatus();
}

Result<EngineConfig> loadEngineConfig(const std::string& yaml_path) {
  try {
    const YAML::Node root = YAML::LoadFile(yaml_path);
    const YAML::Node engine = root["engine"];
    if (!engine || !engine.IsMap()) {
      return Result<EngineConfig>::failure(
          invalidConfig("missing engine mapping"));
    }

    EngineConfig config;
    std::int64_t max_lateness_ms = config.max_lateness_ns / 1'000'000;
    readIfPresent(engine, "max_lateness_ms", max_lateness_ms);
    if (max_lateness_ms < 0 ||
        max_lateness_ms > std::numeric_limits<TimestampNs>::max() / 1'000'000) {
      return Result<EngineConfig>::failure(invalidConfig(
          "max_lateness_ms is negative or overflows nanoseconds"));
    }
    config.max_lateness_ns = max_lateness_ms * 1'000'000;
    readIfPresent(engine, "loop_queue_capacity", config.loop_queue_capacity);
    readIfPresent(engine, "backend_queue_capacity",
                  config.backend_queue_capacity);
    readIfPresent(engine, "map_queue_capacity", config.map_queue_capacity);
    readIfPresent(engine, "plugin_deadline_ms", config.plugin_deadline_ms);
    readIfPresent(engine, "loop_max_fitness", config.loop_max_fitness);
    readIfPresent(engine, "loop_min_overlap", config.loop_min_overlap);
    readIfPresent(engine, "loop_max_translation_deviation_m",
                  config.loop_max_translation_deviation_m);
    readIfPresent(engine, "loop_max_rotation_deviation_rad",
                  config.loop_max_rotation_deviation_rad);

    if (const Status status = validateEngineConfig(config); !status.isOk()) {
      return Result<EngineConfig>::failure(status);
    }
    return Result<EngineConfig>::success(config);
  } catch (const std::exception& exception) {
    return Result<EngineConfig>::failure(invalidConfig(exception.what()));
  } catch (...) {
    return Result<EngineConfig>::failure(
        invalidConfig("unknown YAML parsing failure"));
  }
}

}  // namespace zkyd
