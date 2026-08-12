#pragma once

#include <cstddef>
#include <vector>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/core/types.hpp"

namespace zkyd {

struct SubmapBuildResult {
  LocalSubmap submap;
  Pose3D initial_guess;
};

class SubmapBuilder {
 public:
  explicit SubmapBuilder(std::size_t half_window = 5);

  Result<SubmapBuildResult> build(
      const LoopCandidate& candidate, const LocalMapFrame& current,
      const std::vector<LocalMapFrame>& trajectory) const;

 private:
  std::size_t half_window_;
};

}  // namespace zkyd
