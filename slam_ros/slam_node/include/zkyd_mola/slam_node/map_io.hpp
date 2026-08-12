#pragma once

#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/engine/outputs.hpp"
#include "zkyd_mola/slam_node/ros_conversions.hpp"

namespace zkyd::slam_node {

struct MapArchiveProvenance {
  FrameNames frames;
  PluginClassIds plugins;
  std::vector<std::pair<std::string, std::string>> parameter_summary;
};

struct MapArchive {
  EngineOutputSnapshot snapshot;
  MapArchiveProvenance provenance;
};

Status saveMapArchive(const std::filesystem::path& absolute_path,
                      const MapArchive& archive);
Result<MapArchive> loadMapArchive(const std::filesystem::path& absolute_path);

}  // namespace zkyd::slam_node
