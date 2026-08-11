#include <gtest/gtest.h>

#include "zkyd_mola/engine/reorder_buffer.hpp"

#include <vector>

using namespace zkyd;

namespace {

LocalMapFrame frame(KeyframeId id, TimestampNs timestamp_ns) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = timestamp_ns;
  return result;
}

std::vector<TimestampNs> timestamps(
    const std::vector<LocalMapFrame>& frames) {
  std::vector<TimestampNs> result;
  for (const LocalMapFrame& item : frames) {
    result.push_back(item.timestamp_ns);
  }
  return result;
}

}  // namespace

TEST(ReorderBuffer, FlushesAllFramesInSourceTimestampOrder) {
  ReorderBuffer buffer(3'000'000'000);

  ASSERT_TRUE(buffer.push(frame(1, 100'000'000)).ok());
  ASSERT_TRUE(buffer.push(frame(4, 3'000'000'000)).ok());
  ASSERT_TRUE(buffer.push(frame(3, 2'000'000'000)).ok());
  ASSERT_TRUE(buffer.push(frame(2, 1'500'000'000)).ok());

  EXPECT_EQ(timestamps(buffer.flush()),
            (std::vector<TimestampNs>{100'000'000, 1'500'000'000,
                                      2'000'000'000, 3'000'000'000}));
  EXPECT_EQ(buffer.size(), 0u);
}

TEST(ReorderBuffer, DrainsOnlyFramesAtOrBehindWatermark) {
  ReorderBuffer buffer(1'000'000'000);

  const auto first = buffer.push(frame(1, 2'000'000'000));
  ASSERT_TRUE(first.ok());
  EXPECT_TRUE(first.value->empty());

  const auto second = buffer.push(frame(2, 4'000'000'000));
  ASSERT_TRUE(second.ok());
  ASSERT_EQ(second.value->size(), 1u);
  EXPECT_EQ(second.value->front().timestamp_ns, 2'000'000'000);
}

TEST(ReorderBuffer, RejectsLateAndDuplicateSourceIdentity) {
  ReorderBuffer buffer(1'000'000'000);
  ASSERT_TRUE(buffer.push(frame(1, 2'000'000'000)).ok());
  ASSERT_TRUE(buffer.push(frame(2, 4'000'000'000)).ok());

  const auto late = buffer.push(frame(3, 1'000'000'000));
  EXPECT_FALSE(late.ok());
  EXPECT_EQ(late.status.code, ErrorCode::InvalidData);
  EXPECT_EQ(late.status.operation, "rejectLateFrame");

  const auto duplicate_id = buffer.push(frame(2, 5'000'000'000));
  EXPECT_FALSE(duplicate_id.ok());
  EXPECT_EQ(duplicate_id.status.operation, "rejectDuplicateFrame");

  const auto duplicate_timestamp = buffer.push(frame(4, 4'000'000'000));
  EXPECT_FALSE(duplicate_timestamp.ok());
  EXPECT_EQ(duplicate_timestamp.status.operation, "rejectDuplicateFrame");
}
