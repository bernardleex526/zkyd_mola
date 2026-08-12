#pragma once

#include <cstdint>
#include <memory>

#include "zkyd_mola/core/plugin.hpp"

namespace zkyd {

class Open3dGicpRegistration final : public RegistrationPlugin {
 public:
  Open3dGicpRegistration();
  ~Open3dGicpRegistration() override;

  Open3dGicpRegistration(const Open3dGicpRegistration&) = delete;
  Open3dGicpRegistration& operator=(const Open3dGicpRegistration&) = delete;

  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override;
  Status resetSession() override;
  Status start() override;
  Status stop() override;
  ModuleHealth health() const override;
  Result<RegistrationResult> align(const LocalMapFrame& current,
                                   const LocalSubmap& candidate,
                                   const Pose3D& initial_guess) override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace zkyd
