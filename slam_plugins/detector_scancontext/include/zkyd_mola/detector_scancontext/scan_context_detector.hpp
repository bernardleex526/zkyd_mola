#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <cstdint>
#include <memory>

namespace zkyd {

class ScanContextDetector final : public LoopDetectorPlugin {
 public:
  ScanContextDetector();
  ~ScanContextDetector() override;

  ScanContextDetector(const ScanContextDetector&) = delete;
  ScanContextDetector& operator=(const ScanContextDetector&) = delete;

  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;
  Status addFrame(const LocalMapFrame& frame) override;
  Result<std::vector<LoopCandidate>> detect(
      const LocalMapFrame& frame) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd
