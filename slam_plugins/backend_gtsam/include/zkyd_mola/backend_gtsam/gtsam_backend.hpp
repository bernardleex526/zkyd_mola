#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>

namespace zkyd {

class GtsamBackend final : public BackendPlugin {
 public:
  GtsamBackend();
  ~GtsamBackend() override;

  GtsamBackend(const GtsamBackend&) = delete;
  GtsamBackend& operator=(const GtsamBackend&) = delete;

  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;

  Status addKeyframe(const LocalMapFrame& frame) override;
  Status addConstraint(const RelativeConstraint& constraint) override;
  Result<TrajectoryRevision> optimize() override;

  std::size_t keyCount() const;
  std::size_t gaugePriorCount() const;
  std::size_t externalConstraintCount() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd
