#pragma once

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/core/types.hpp"

#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

namespace zkyd {

class ReorderBuffer {
 public:
  explicit ReorderBuffer(TimestampNs max_lateness_ns = 0);

  void reset(TimestampNs max_lateness_ns);
  Result<std::vector<LocalMapFrame>> push(LocalMapFrame frame);
  std::vector<LocalMapFrame> flush();
  std::size_t size() const noexcept { return buffered_frames_.size(); }

 private:
  std::vector<LocalMapFrame> drainReady();
  TimestampNs watermark() const noexcept;

  TimestampNs max_lateness_ns_ = 0;
  std::optional<TimestampNs> max_seen_timestamp_ns_;
  std::optional<TimestampNs> last_committed_timestamp_ns_;
  std::map<std::pair<TimestampNs, KeyframeId>, LocalMapFrame>
      buffered_frames_;
  std::set<KeyframeId> seen_keyframe_ids_;
  std::set<TimestampNs> seen_timestamps_ns_;
};

}  // namespace zkyd
