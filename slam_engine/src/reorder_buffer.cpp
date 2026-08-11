#include "zkyd_mola/engine/reorder_buffer.hpp"

#include <algorithm>
#include <limits>
#include <string>
#include <utility>

namespace zkyd {
namespace {

Result<std::vector<LocalMapFrame>> rejected(const char* operation,
                                            const char* message) {
  return Result<std::vector<LocalMapFrame>>::failure(Status::error(
      ErrorCode::InvalidData, "reorder_buffer", operation, message));
}

}  // namespace

ReorderBuffer::ReorderBuffer(TimestampNs max_lateness_ns) {
  reset(max_lateness_ns);
}

void ReorderBuffer::reset(TimestampNs max_lateness_ns) {
  max_lateness_ns_ = max_lateness_ns;
  max_seen_timestamp_ns_.reset();
  last_committed_timestamp_ns_.reset();
  buffered_frames_.clear();
  seen_keyframe_ids_.clear();
  seen_timestamps_ns_.clear();
}

Result<std::vector<LocalMapFrame>> ReorderBuffer::push(LocalMapFrame frame) {
  if (seen_keyframe_ids_.count(frame.keyframe_id) != 0U) {
    return rejected("rejectDuplicateFrame", "duplicate keyframe id");
  }
  if (seen_timestamps_ns_.count(frame.timestamp_ns) != 0U) {
    return rejected("rejectDuplicateFrame", "duplicate source timestamp");
  }
  if ((last_committed_timestamp_ns_.has_value() &&
       frame.timestamp_ns <= *last_committed_timestamp_ns_) ||
      (max_seen_timestamp_ns_.has_value() &&
       frame.timestamp_ns <= watermark())) {
    return rejected("rejectLateFrame", "frame arrived behind watermark");
  }

  seen_keyframe_ids_.insert(frame.keyframe_id);
  seen_timestamps_ns_.insert(frame.timestamp_ns);
  if (!max_seen_timestamp_ns_.has_value() ||
      frame.timestamp_ns > *max_seen_timestamp_ns_) {
    max_seen_timestamp_ns_ = frame.timestamp_ns;
  }
  buffered_frames_.emplace(
      std::make_pair(frame.timestamp_ns, frame.keyframe_id), std::move(frame));
  return Result<std::vector<LocalMapFrame>>::success(drainReady());
}

std::vector<LocalMapFrame> ReorderBuffer::flush() {
  std::vector<LocalMapFrame> frames;
  frames.reserve(buffered_frames_.size());
  for (auto& entry : buffered_frames_) {
    last_committed_timestamp_ns_ = entry.first.first;
    frames.push_back(std::move(entry.second));
  }
  buffered_frames_.clear();
  return frames;
}

std::vector<LocalMapFrame> ReorderBuffer::drainReady() {
  std::vector<LocalMapFrame> frames;
  if (!max_seen_timestamp_ns_.has_value()) {
    return frames;
  }

  const TimestampNs ready_through = watermark();
  auto iterator = buffered_frames_.begin();
  while (iterator != buffered_frames_.end() &&
         iterator->first.first <= ready_through) {
    last_committed_timestamp_ns_ = iterator->first.first;
    frames.push_back(std::move(iterator->second));
    iterator = buffered_frames_.erase(iterator);
  }
  return frames;
}

TimestampNs ReorderBuffer::watermark() const noexcept {
  if (!max_seen_timestamp_ns_.has_value()) {
    return std::numeric_limits<TimestampNs>::min();
  }
  if (*max_seen_timestamp_ns_ <
      std::numeric_limits<TimestampNs>::min() + max_lateness_ns_) {
    return std::numeric_limits<TimestampNs>::min();
  }
  return *max_seen_timestamp_ns_ - max_lateness_ns_;
}

}  // namespace zkyd
