#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <cstdint>
#include <memory>

namespace zkyd {

class VoxelGlobalMap final : public GlobalMapPlugin {
 public:
  VoxelGlobalMap();
  ~VoxelGlobalMap() override;

  VoxelGlobalMap(const VoxelGlobalMap&) = delete;
  VoxelGlobalMap& operator=(const VoxelGlobalMap&) = delete;

  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;

  Result<MapRevision> rebuild(
      const std::vector<LocalMapFrame>& frames,
      const TrajectoryRevision& trajectory) override;

  std::shared_ptr<const MapRevision> snapshot() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd
