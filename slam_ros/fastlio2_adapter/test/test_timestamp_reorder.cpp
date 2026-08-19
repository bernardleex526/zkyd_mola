#include "zkyd_mola/fastlio2_adapter/timestamp_reorder.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace {

TEST(TimestampReorderBuffer, HoldsWindowAndEmitsChronologically) {
  zkyd_mola::fastlio2_adapter::TimestampReorderBuffer<int> buffer(10);
  std::vector<int> emitted;
  const auto emit = [&emitted](int value) { emitted.push_back(value); };

  buffer.push(100, 1, emit);
  buffer.push(90, 2, emit);
  EXPECT_TRUE(emitted.empty());

  buffer.push(200, 3, emit);
  EXPECT_EQ(emitted, (std::vector<int>{2, 1}));

  buffer.flush(emit);
  EXPECT_EQ(emitted, (std::vector<int>{2, 1, 3}));
}

TEST(TimestampReorderBuffer, DropsMessagesArrivingAfterWatermark) {
  zkyd_mola::fastlio2_adapter::TimestampReorderBuffer<int> buffer(10);
  std::vector<int> emitted;
  const auto emit = [&emitted](int value) { emitted.push_back(value); };

  buffer.push(100, 1, emit);
  buffer.push(200, 2, emit);
  buffer.push(50, 3, emit);

  EXPECT_EQ(emitted, (std::vector<int>{1}));
  EXPECT_EQ(buffer.dropped_late_count(), 1U);
}

TEST(MonotonicTimestamp, ClampsLateStampsWithoutChangingArrivalOrder) {
  zkyd_mola::fastlio2_adapter::MonotonicTimestamp normalizer;

  EXPECT_EQ(normalizer.normalize(100), 100);
  EXPECT_EQ(normalizer.normalize(90), 101);
  EXPECT_EQ(normalizer.normalize(200), 200);
  EXPECT_EQ(normalizer.adjusted_count(), 1U);
}

}  // namespace
