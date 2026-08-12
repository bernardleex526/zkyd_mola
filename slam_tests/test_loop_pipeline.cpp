#include <gtest/gtest.h>

#include "test_fakes.hpp"
#include "zkyd_mola/detector_scancontext/scan_context_detector.hpp"
#include "zkyd_mola/engine/engine.hpp"

#include <cmath>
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

LocalMapFrame sceneFrame(KeyframeId id, int cell_id = 0) {
  LocalMapFrame result = frame(id);
  result.local_cloud.points.clear();
  const double pi = std::acos(-1.0);
  for (int ring = 0; ring < 5; ++ring) {
    const double radius = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int sector = 0; sector < 16; ++sector) {
      if ((sector + cell_id) % 3 == 0) {
        continue;
      }
      const double angle = 2.0 * pi * sector / 16.0;
      result.local_cloud.points.push_back(
          {static_cast<float>(radius * std::cos(angle)),
           static_cast<float>(radius * std::sin(angle)), static_cast<float>(z),
           0.0F});
    }
  }
  return result;
}

LocalMapFrame wallFrame(KeyframeId id) {
  LocalMapFrame result = frame(id);
  result.local_cloud.points.clear();
  for (int x = 0; x < 30; ++x) {
    for (int z = 0; z < 5; ++z) {
      result.local_cloud.points.push_back(
          {0.5F + 0.15F * x, 0.0F, 0.1F * z, 0.0F});
    }
  }
  return result;
}

struct PipelineFixture {
  std::shared_ptr<FakeLoopDetector> detector =
      std::make_shared<FakeLoopDetector>();
  std::shared_ptr<FakeRegistration> registration =
      std::make_shared<FakeRegistration>();
  std::shared_ptr<FakeBackend> backend = std::make_shared<FakeBackend>();
  std::shared_ptr<FakeGlobalMap> global_map = std::make_shared<FakeGlobalMap>();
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

TEST(LoopPipeline, ScanContextRejectsGeometricallyDifferentPlace) {
  ScanContextDetector detector;
  ParameterMap parameters;
  parameters["min_keyframe_gap"] = std::int64_t{1};
  parameters["score_threshold"] = 0.7;
  ASSERT_TRUE(detector.configure(parameters).isOk());
  ASSERT_TRUE(detector.resetSession().isOk());
  ASSERT_TRUE(detector.start().isOk());
  ASSERT_TRUE(detector.addFrame(sceneFrame(1)).isOk());

  const auto detected = detector.detect(wallFrame(100));

  ASSERT_TRUE(detected.ok());
  EXPECT_TRUE(detected.value->empty());
}

TEST(LoopPipeline, ScanContextRejectsRecentKeyframeByIdGap) {
  ScanContextDetector detector;
  ParameterMap parameters;
  parameters["min_keyframe_gap"] = std::int64_t{5};
  parameters["score_threshold"] = 0.7;
  ASSERT_TRUE(detector.configure(parameters).isOk());
  ASSERT_TRUE(detector.resetSession().isOk());
  ASSERT_TRUE(detector.start().isOk());
  ASSERT_TRUE(detector.addFrame(sceneFrame(1)).isOk());

  const auto recent = detector.detect(sceneFrame(3));
  const auto old_enough = detector.detect(sceneFrame(10));

  ASSERT_TRUE(recent.ok());
  ASSERT_TRUE(old_enough.ok());
  EXPECT_TRUE(recent.value->empty());
  ASSERT_EQ(old_enough.value->size(), 1u);
  EXPECT_EQ(old_enough.value->front().keyframe_id, 1u);
}

TEST(LoopPipeline, ScanContextIsInvariantToSectorAlignedYaw) {
  ScanContextDetector detector;
  ParameterMap parameters;
  parameters["min_keyframe_gap"] = std::int64_t{1};
  parameters["score_threshold"] = 0.7;
  ASSERT_TRUE(detector.configure(parameters).isOk());
  ASSERT_TRUE(detector.resetSession().isOk());
  ASSERT_TRUE(detector.start().isOk());
  ASSERT_TRUE(detector.addFrame(sceneFrame(1)).isOk());

  LocalMapFrame rotated = sceneFrame(100);
  const double yaw = std::acos(-1.0) / 6.0;
  for (PointXYZI& point : rotated.local_cloud.points) {
    const float x = point.x;
    const float y = point.y;
    point.x = static_cast<float>(x * std::cos(yaw) - y * std::sin(yaw));
    point.y = static_cast<float>(x * std::sin(yaw) + y * std::cos(yaw));
  }
  const auto detected = detector.detect(rotated);

  ASSERT_TRUE(detected.ok());
  ASSERT_EQ(detected.value->size(), 1u);
  EXPECT_GT(detected.value->front().descriptor_score, 0.9);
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
  fixture.registration->result = Result<RegistrationResult>::success(rejected);
  ASSERT_TRUE(engine.feed(frame(2, 2.0)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  EXPECT_EQ(fixture.backend->constraints.size(), 1u);
  EXPECT_EQ(engine.sessionState().loop_constraints, 0u);
  EXPECT_EQ(engine.metrics().loop_registration_rejected, 1u);
}
