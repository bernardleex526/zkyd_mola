#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <utility>

namespace zkyd_mola::fastlio2_adapter {

class MonotonicTimestamp {
 public:
  [[nodiscard]] std::int64_t normalize(std::int64_t stamp_ns) {
    if (!has_last_ || stamp_ns >= last_stamp_ns_) {
      last_stamp_ns_ = stamp_ns;
      has_last_ = true;
      return stamp_ns;
    }

    ++adjusted_count_;
    if (last_stamp_ns_ < std::numeric_limits<std::int64_t>::max()) {
      ++last_stamp_ns_;
    }
    return last_stamp_ns_;
  }

  [[nodiscard]] std::size_t adjusted_count() const { return adjusted_count_; }

 private:
  std::int64_t last_stamp_ns_{0};
  std::size_t adjusted_count_{0};
  bool has_last_{false};
};

/**
 * Bounded timestamp reorder buffer for sensor messages.
 *
 * The callback is invoked in non-decreasing timestamp order once a message is
 * older than the configured watermark. Messages that arrive after their
 * timestamp has already been emitted are dropped instead of regressing the
 * downstream estimator clock.
 */
template <typename Payload>
class TimestampReorderBuffer {
 public:
  explicit TimestampReorderBuffer(std::int64_t window_ns)
      : window_ns_(window_ns < 0 ? 0 : window_ns) {}

  template <typename Emit>
  void push(std::int64_t stamp_ns, Payload payload, Emit&& emit) {
    if (has_published_ && stamp_ns < published_stamp_ns_) {
      ++dropped_late_count_;
      return;
    }

    if (!has_seen_ || stamp_ns > newest_seen_stamp_ns_) {
      newest_seen_stamp_ns_ = stamp_ns;
      has_seen_ = true;
    }
    pending_.emplace(stamp_ns, std::move(payload));
    flush_until(watermark(), std::forward<Emit>(emit));
  }

  template <typename Emit>
  void flush(Emit&& emit) {
    flush_until(std::numeric_limits<std::int64_t>::max(),
                std::forward<Emit>(emit));
  }

  [[nodiscard]] std::size_t dropped_late_count() const {
    return dropped_late_count_;
  }

  [[nodiscard]] std::size_t pending_count() const { return pending_.size(); }

 private:
  [[nodiscard]] std::int64_t watermark() const {
    if (newest_seen_stamp_ns_ <= window_ns_) {
      return std::numeric_limits<std::int64_t>::min();
    }
    return newest_seen_stamp_ns_ - window_ns_;
  }

  template <typename Emit>
  void flush_until(std::int64_t watermark_ns, Emit&& emit) {
    while (!pending_.empty() && pending_.begin()->first < watermark_ns) {
      auto entry = pending_.begin();
      const auto stamp_ns = entry->first;
      Payload payload = std::move(entry->second);
      pending_.erase(entry);
      if (has_published_ && stamp_ns < published_stamp_ns_) {
        ++dropped_late_count_;
        continue;
      }
      published_stamp_ns_ = stamp_ns;
      has_published_ = true;
      std::forward<Emit>(emit)(std::move(payload));
    }
  }

  const std::int64_t window_ns_;
  std::multimap<std::int64_t, Payload> pending_;
  std::int64_t newest_seen_stamp_ns_{0};
  std::int64_t published_stamp_ns_{0};
  std::size_t dropped_late_count_{0};
  bool has_seen_{false};
  bool has_published_{false};
};

}  // namespace zkyd_mola::fastlio2_adapter
