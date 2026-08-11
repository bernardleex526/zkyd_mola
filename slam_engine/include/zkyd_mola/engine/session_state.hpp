#pragma once

#include "zkyd_mola/core/types.hpp"

#include <cstddef>

namespace zkyd {

struct SessionState {
  std::size_t accepted_frames = 0;
  std::size_t late_frame_dropped = 0;
  std::size_t duplicate_frames_rejected = 0;
  std::size_t loop_constraints = 0;
  RevisionId trajectory_revision = 0;
  RevisionId map_revision = 0;
};

}  // namespace zkyd
