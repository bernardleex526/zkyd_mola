#include <gtest/gtest.h>

#include "test_fakes.hpp"
#include "zkyd_mola/detector_scancontext/scan_context_detector.hpp"
#include "zkyd_mola/engine/engine.hpp"

#include <memory>

using namespace zkyd;
using namespace zkyd::test;

namespace {

LocalMapFrame frame(KeyframeId id, double x = 0.0) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "lidar";
  result.T_odom_base.t.x() = x;
  result.local_cloud.points = {
      {1.0F, 0.0F, 1.0F, 1.0F},
      {2.0F, 1.0F, 2.0F, 1.0F},
      {-1.0F, 2.0F, 1.5F, 1.0F},
  };
  return result;
}

struct PipelineFixture {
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

}  // namespace

TEST(LoopPipeline, ScanContextProducesCandidateRatherThanConstraint) {
  ScanContextDetector detector;
  ParameterMap parameters;
  parameters["min_keyframe_gap"] = std::int64_t{1};
  parameters["score_threshold"] = 0.8;
  ASSERT_TRUE(detector.configure(parameters).isOk());
  ASSERT_TRUE(detector.resetSession().isOk());
  ASSERT_TRUE(detector.start().isOk());
  ASSERT_TRUE(detector.addFrame(frame(1)).isOk());

  const auto detected = detector.detect(frame(10));

  ASSERT_TRUE(detected.ok());
  ASSERT_EQ(detected.value->size(), 1u);
  EXPECT_EQ(detected.value->front().keyframe_id, 1u);
  EXPECT_GE(detected.value->front().descriptor_score, 0.8);
}

TEST(LoopPipeline, SubmitsLoopOnlyAfterVerifiedRegistration) {
  Engine engine;
  PipelineFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 0;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  LoopCandidate candidate;
  candidate.keyframe_id = 1;
  candidate.descriptor_score = 0.95;
  fixture.detector->detect_result =
      Result<std::vector<LoopCandidate>>::success({candidate});
  RegistrationResult registration;
  registration.converged = true;
  registration.fitness = 0.1;
  registration.overlap = 0.8;
  registration.T_candidate_current.t.x() = 2.0;
  registration.information = Matrix6d::Identity() * 10.0;
  fixture.registration->result =
      Result<RegistrationResult>::success(registration);

  ASSERT_TRUE(engine.feed(frame(2, 2.0)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  ASSERT_EQ(fixture.backend->constraints.size(), 2u);
  const RelativeConstraint& loop = fixture.backend->constraints.back();
  EXPECT_EQ(loop.type, ConstraintType::Loop);
  EXPECT_EQ(loop.from, 1u);
  EXPECT_EQ(loop.to, 2u);
  EXPECT_DOUBLE_EQ(loop.T_from_to.t.x(), 2.0);
  EXPECT_EQ(engine.sessionState().loop_constraints, 1u);
}

TEST(LoopPipeline, RejectsUnconvergedOrInvalidRegistration) {
  Engine engine;
  PipelineFixture fixture;
  EngineConfig config;
  config.max_lateness_ns = 0;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  LoopCandidate candidate;
  candidate.keyframe_id = 1;
  fixture.detector->detect_result =
      Result<std::vector<LoopCandidate>>::success({candidate});
  RegistrationResult rejected;
  rejected.converged = false;
  rejected.overlap = 1.0;
  fixture.registration->result =
      Result<RegistrationResult>::success(rejected);
  ASSERT_TRUE(engine.feed(frame(2, 2.0)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  EXPECT_EQ(fixture.backend->constraints.size(), 1u);
  EXPECT_EQ(engine.sessionState().loop_constraints, 0u);
  EXPECT_EQ(engine.metrics().loop_registration_rejected, 1u);
}
