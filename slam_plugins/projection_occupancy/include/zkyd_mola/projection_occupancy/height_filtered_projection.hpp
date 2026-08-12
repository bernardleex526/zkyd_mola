#pragma once

#include <cstdint>
#include <memory>

#include "zkyd_mola/core/plugin.hpp"

namespace zkyd {

class HeightFilteredProjection final : public MapProjectionPlugin {
 public:
  HeightFilteredProjection();
  ~HeightFilteredProjection() override;

  HeightFilteredProjection(const HeightFilteredProjection&) = delete;
  HeightFilteredProjection& operator=(const HeightFilteredProjection&) = delete;

  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;
  Result<OccupancyGrid2D> project(const MapRevision& map) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd
