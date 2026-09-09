#include <gtest/gtest.h>

#include "test_fakes.hpp"
#include "zkyd_mola/engine/engine.hpp"

#include <memory>
#include <vector>

using namespace zkyd;
using namespace zkyd::test;

namespace {

struct OrderingFixture {
  std::shared_ptr<FakeLoopDetector> detector =
      std::make_shared<FakeLoopDetector>();
  std::shared_ptr<FakeRegistration> registration =
      std::make_shared<FakeRegistration>();
  std::shared_ptr<FakeBackend> backend = std::make_shared<FakeBackend>();
  std::shared_ptr<FakeGlobalMap> global_map =
      std::make_shared<FakeGlobalMap>();
  std::shared_ptr<FakeMapProjection> projection =
      std::make_shared<FakeMapProjection>();

  PluginSet plugins() const {
    return {{"detector", {}, detector},
            {"registration", {}, registration},
            {"backend", {}, backend},
            {"global_map", {}, global_map},
            {"projection", {}, projection}};
  }
};

LocalMapFrame validFrame(KeyframeId id, TimestampNs timestamp_ns,
                         double x_metres) {
  LocalMapFrame frame;
  frame.keyframe_id = id;
  frame.timestamp_ns = timestamp_ns;
  frame.odom_frame = "odom";
  frame.base_frame = "base_link";
  frame.cloud_frame = "lidar";
  frame.T_odom_base.t.x() = x_metres;
  frame.local_cloud.points.push_back(
      {static_cast<float>(x_metres), 0.0F, 0.0F, 1.0F});
  return frame;
}

}  // namespace

TEST(EngineOrdering, BuildsOdometryEdgesFromCommittedTimestampOrder) {
  Engine engine;
  OrderingFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 3'000'000'000;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());

  ASSERT_TRUE(engine.feed(validFrame(10, 100'000'000, 0.1)).isOk());
  ASSERT_TRUE(engine.feed(validFrame(30, 3'000'000'000, 3.0)).isOk());
  ASSERT_TRUE(engine.feed(validFrame(20, 2'000'000'000, 2.0)).isOk());
  ASSERT_TRUE(engine.feed(validFrame(15, 1'500'000'000, 1.5)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  ASSERT_EQ(fixture.backend->keyframes.size(), 4u);
  EXPECT_EQ(fixture.backend->keyframes[0].keyframe_id, 10u);
  EXPECT_EQ(fixture.backend->keyframes[1].keyframe_id, 15u);
  EXPECT_EQ(fixture.backend->keyframes[2].keyframe_id, 20u);
  EXPECT_EQ(fixture.backend->keyframes[3].keyframe_id, 30u);

  ASSERT_EQ(fixture.backend->constraints.size(), 3u);
  EXPECT_EQ(fixture.backend->constraints[0].from, 10u);
  EXPECT_EQ(fixture.backend->constraints[0].to, 15u);
  EXPECT_EQ(fixture.backend->constraints[1].from, 15u);
  EXPECT_EQ(fixture.backend->constraints[1].to, 20u);
  EXPECT_EQ(fixture.backend->constraints[2].from, 20u);
  EXPECT_EQ(fixture.backend->constraints[2].to, 30u);
  for (const auto& constraint : fixture.backend->constraints) {
    EXPECT_EQ(constraint.type, ConstraintType::Odometry);
  }
}

TEST(EngineOrdering, DropsFrameThatArrivesBehindWatermarkWithoutBackendMutation) {
  Engine engine;
  OrderingFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 1'000'000'000;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(validFrame(1, 2'000'000'000, 2.0)).isOk());
  ASSERT_TRUE(engine.feed(validFrame(2, 4'000'000'000, 4.0)).isOk());
  ASSERT_EQ(fixture.backend->keyframes.size(), 1u);

  const Status status =
      engine.feed(validFrame(3, 1'000'000'000, 1.0));

  EXPECT_EQ(status.code, ErrorCode::InvalidData);
  EXPECT_EQ(engine.sessionState().late_frame_dropped, 1u);
  EXPECT_EQ(fixture.backend->keyframes.size(), 1u);
  EXPECT_TRUE(fixture.backend->constraints.empty());
}

TEST(EngineOrdering, RejectsDuplicateIdOrTimestampBeforeCommit) {
  Engine engine;
  OrderingFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 10'000'000'000;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(validFrame(1, 1'000'000'000, 1.0)).isOk());

  EXPECT_EQ(engine.feed(validFrame(1, 2'000'000'000, 2.0)).code,
            ErrorCode::InvalidData);
  EXPECT_EQ(engine.feed(validFrame(2, 1'000'000'000, 1.0)).code,
            ErrorCode::InvalidData);
  EXPECT_EQ(engine.sessionState().duplicate_frames_rejected, 2u);
  EXPECT_EQ(engine.sessionState().accepted_frames, 1u);
  EXPECT_TRUE(fixture.backend->keyframes.empty());
}


TEST(EngineOrdering, CarriesOdometryUncertaintyIntoBackendConstraints) {
  Engine engine;
  OrderingFixture fixture;
  ASSERT_TRUE(engine.configure(EngineConfig{}, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  auto first = validFrame(1, 1000000000, 0.);
  auto second = validFrame(2, 2000000000, 1.);
  first.odom_covariance = second.odom_covariance = .0001 * Matrix6d::Identity();
  ASSERT_TRUE(engine.feed(first).isOk());
  ASSERT_TRUE(engine.feed(second).isOk());
  ASSERT_TRUE(engine.flush().isOk());
  ASSERT_EQ(fixture.backend->constraints.size(), 1U);
  EXPECT_NEAR(fixture.backend->constraints.front().information(3,3), 5000., 1e-6);
}


TEST(EngineOrdering, InvalidPropagationDoesNotInsertOrphanBackendKeyframe) {
  Engine engine;
  OrderingFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 0;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(validFrame(1,1000000000,0.)).isOk());
  auto second = validFrame(2,2000000000,1e308);
  second.local_cloud.points.front().x = 1.F;
  const auto status = engine.feed(second);
  EXPECT_FALSE(status.isOk());
  ASSERT_EQ(fixture.backend->keyframes.size(),1U);
  EXPECT_EQ(fixture.backend->keyframes.front().keyframe_id,1U);
  EXPECT_TRUE(fixture.backend->constraints.empty());
}
