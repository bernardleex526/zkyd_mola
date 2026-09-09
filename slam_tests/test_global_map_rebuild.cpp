#include <gtest/gtest.h>

#include "test_fakes.hpp"
#ifdef ZKYD_ENABLE_GTSAM_TESTS
#include "zkyd_mola/backend_gtsam/gtsam_backend.hpp"
#endif
#include <memory>

#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/map_voxel/voxel_global_map.hpp"

using namespace zkyd;
using namespace zkyd::test;

namespace {

LocalMapFrame frame(KeyframeId id, double odom_x, float point_x = 0.0F) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "lidar";
  result.T_odom_base.t.x() = odom_x;
  result.local_cloud.points.push_back({point_x, 0.0F, 0.0F, 1.0F});
  return result;
}

TrajectoryRevision trajectory(RevisionId revision, KeyframeId id,
                              double map_x) {
  TrajectoryRevision result;
  result.revision_id = revision;
  Pose3D pose;
  pose.t.x() = map_x;
  result.T_map_base_by_keyframe.emplace(id, pose);
  return result;
}

void startMap(VoxelGlobalMap& map) {
  ASSERT_TRUE(map.configure({}).isOk());
  ASSERT_TRUE(map.resetSession().isOk());
  ASSERT_TRUE(map.start().isOk());
}

struct EngineFixture {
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

TEST(GlobalMapRebuild, UsesOptimizedPoseInsteadOfRawOdometryPose) {
  VoxelGlobalMap map;
  startMap(map);
  const LocalMapFrame local = frame(1, 1.0);
  const TrajectoryRevision optimized = trajectory(1, 1, 100.0);

  const auto rebuilt = map.rebuild({local}, optimized);

  ASSERT_TRUE(rebuilt.ok());
  ASSERT_EQ(rebuilt.value->points.points.size(), 1u);
  EXPECT_FLOAT_EQ(rebuilt.value->points.points.front().x, 100.0F);
  EXPECT_EQ(rebuilt.value->revision_id, 1u);
}

TEST(GlobalMapRebuild, ReplayingSameRevisionIsIdempotent) {
  VoxelGlobalMap map;
  startMap(map);
  const std::vector<LocalMapFrame> frames{frame(1, 1.0, 0.25F)};
  const TrajectoryRevision optimized = trajectory(9, 1, 10.0);

  const auto first = map.rebuild(frames, optimized);
  const std::shared_ptr<const MapRevision> first_snapshot = map.snapshot();
  const auto second = map.rebuild(frames, optimized);
  const std::shared_ptr<const MapRevision> second_snapshot = map.snapshot();

  ASSERT_TRUE(first.ok());
  ASSERT_TRUE(second.ok());
  ASSERT_TRUE(first_snapshot);
  EXPECT_EQ(first_snapshot, second_snapshot);
  EXPECT_EQ(first.value->revision_id, second.value->revision_id);
  EXPECT_EQ(first.value->points.points.size(),
            second.value->points.points.size());
  ASSERT_EQ(first.value->points.points.size(), 1u);
  EXPECT_FLOAT_EQ(first.value->points.points[0].x,
                  second.value->points.points[0].x);
}

TEST(GlobalMapRebuild, FailedNewRevisionPreservesLastValidSnapshot) {
  VoxelGlobalMap map;
  startMap(map);
  ASSERT_TRUE(map.rebuild({frame(1, 1.0)}, trajectory(1, 1, 5.0)).ok());
  const std::shared_ptr<const MapRevision> valid_snapshot = map.snapshot();

  TrajectoryRevision missing_pose;
  missing_pose.revision_id = 2;
  const auto failed = map.rebuild({frame(1, 1.0)}, missing_pose);

  EXPECT_FALSE(failed.ok());
  EXPECT_EQ(failed.status.code, ErrorCode::InvalidData);
  EXPECT_EQ(map.snapshot(), valid_snapshot);
  EXPECT_EQ(map.snapshot()->revision_id, 1u);
}

TEST(GlobalMapRebuild, EngineConsumesOnlyIncreasingTrajectoryRevisions) {
  Engine engine;
  EngineFixture fixture;
  ASSERT_TRUE(engine.configure(EngineConfig{}, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(frame(1, 1.0)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  fixture.backend->optimize_result =
      Result<TrajectoryRevision>::success(trajectory(1, 1, 100.0));
  MapRevision first_map;
  first_map.revision_id = 1;
  fixture.global_map->rebuild_result = Result<MapRevision>::success(first_map);
  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());
  EXPECT_EQ(fixture.global_map->rebuild_calls, 1u);
  ASSERT_EQ(fixture.global_map->last_frames.size(), 1u);
  EXPECT_DOUBLE_EQ(
      fixture.global_map->last_trajectory.T_map_base_by_keyframe.at(1).t.x(),
      100.0);
  EXPECT_EQ(engine.sessionState().trajectory_revision, 1u);
  EXPECT_EQ(engine.sessionState().map_revision, 1u);

  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());
  EXPECT_EQ(fixture.global_map->rebuild_calls, 1u);

  fixture.backend->optimize_result =
      Result<TrajectoryRevision>::success(trajectory(2, 1, 200.0));
  MapRevision second_map;
  second_map.revision_id = 2;
  fixture.global_map->rebuild_result = Result<MapRevision>::success(second_map);
  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());
  EXPECT_EQ(fixture.global_map->rebuild_calls, 2u);
  EXPECT_EQ(engine.sessionState().trajectory_revision, 2u);
  EXPECT_EQ(engine.sessionState().map_revision, 2u);
}

TEST(GlobalMapRebuild, EnginePublishesOneAtomicSnapshotPerRevision) {
  Engine engine;
  EngineFixture fixture;
  ASSERT_TRUE(engine.configure(EngineConfig{}, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(frame(1, 1.0, 0.5F)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  fixture.backend->optimize_result =
      Result<TrajectoryRevision>::success(trajectory(7, 1, 100.0));
  MapRevision map;
  map.revision_id = 7;
  map.frame_id = "map";
  map.points.points.push_back({100.5F, 0.0F, 0.0F, 1.0F});
  fixture.global_map->rebuild_result = Result<MapRevision>::success(map);
  OccupancyGrid2D occupancy;
  occupancy.revision_id = 7;
  occupancy.frame_id = "map";
  occupancy.width = 1;
  occupancy.height = 1;
  occupancy.cells = {100};
  fixture.projection->project_result =
      Result<OccupancyGrid2D>::success(occupancy);

  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());
  const EngineOutputSnapshot snapshot = engine.outputSnapshot();
  ASSERT_TRUE(snapshot.trajectory.has_value());
  ASSERT_TRUE(snapshot.map.has_value());
  ASSERT_TRUE(snapshot.occupancy.has_value());
  EXPECT_EQ(snapshot.trajectory->revision_id, 7U);
  EXPECT_EQ(snapshot.map->revision_id, 7U);
  EXPECT_EQ(snapshot.occupancy->revision_id, 7U);
  ASSERT_EQ(snapshot.committed_frames.size(), 1U);
  EXPECT_EQ(snapshot.committed_frames.front().keyframe_id, 1U);
  EXPECT_EQ(fixture.projection->project_calls, 1U);
  EXPECT_EQ(fixture.projection->last_map.revision_id, 7U);

  ASSERT_TRUE(engine.feed(frame(2, 2.0, 0.5F)).isOk());
  ASSERT_TRUE(engine.flush().isOk());
  const EngineOutputSnapshot pending = engine.outputSnapshot();
  EXPECT_TRUE(pending.graph_dirty);
  EXPECT_EQ(pending.trajectory->revision_id, 7U);
  EXPECT_EQ(pending.committed_frames.size(), 1U);

  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());
  EXPECT_EQ(fixture.global_map->rebuild_calls, 1U);
  EXPECT_EQ(fixture.projection->project_calls, 1U);
}

#ifdef ZKYD_ENABLE_GTSAM_TESTS
TEST(GlobalMapRebuild, RealBackendAndMapRunThroughEngineWorkers) {
  Engine engine;
  EngineConfig config;
  config.max_lateness_ns = 0;
  auto detector = std::make_shared<FakeLoopDetector>();
  auto registration = std::make_shared<FakeRegistration>();
  auto backend = std::make_shared<GtsamBackend>();
  auto global_map = std::make_shared<VoxelGlobalMap>();
  auto projection = std::make_shared<FakeMapProjection>();
  PluginSet plugins{{"detector", {}, detector},
                    {"registration", {}, registration},
                    {"backend", {}, backend},
                    {"global_map", {}, global_map},
                    {"projection", {}, projection}};
  ASSERT_TRUE(engine.configure(config, std::move(plugins)).isOk());
  ASSERT_TRUE(engine.activate().isOk());

  ASSERT_TRUE(engine.feed(frame(1, 1.0)).isOk());
  ASSERT_TRUE(engine.flush().isOk());
  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());

  EXPECT_EQ(backend->keyCount(), 1u);
  EXPECT_EQ(engine.sessionState().trajectory_revision, 1u);
  EXPECT_EQ(engine.sessionState().map_revision, 1u);
  const std::shared_ptr<const MapRevision> snapshot = global_map->snapshot();
  ASSERT_TRUE(snapshot);
  ASSERT_EQ(snapshot->points.points.size(), 1u);
  EXPECT_NEAR(snapshot->points.points.front().x, 1.0F, 1e-5F);
}
#endif


TEST(GlobalMapRebuild, AppliesCalibrationOnlyToSensorFrameClouds) {
  VoxelGlobalMap map;
  ASSERT_TRUE(map.configure({{"t_base_cloud", std::vector<double>{1., 0., 0., 0., 0., 0., 1.}}}).isOk());
  ASSERT_TRUE(map.resetSession().isOk());
  ASSERT_TRUE(map.start().isOk());
  auto raw = frame(1, 0., 2.F);
  const auto first = map.rebuild({raw}, trajectory(1, 1, 10.));
  ASSERT_TRUE(first.ok());
  ASSERT_EQ(first.value->points.points.size(), 1U);
  EXPECT_FLOAT_EQ(first.value->points.points.front().x, 13.F);
  raw.cloud_frame = raw.base_frame;
  raw.local_cloud.points.front().x = 3.F;
  const auto canonical = map.rebuild({raw}, trajectory(2, 1, 10.));
  ASSERT_TRUE(canonical.ok());
  ASSERT_EQ(canonical.value->points.points.size(), 1U);
  EXPECT_FLOAT_EQ(canonical.value->points.points.front().x, 13.F);
}


TEST(GlobalMapRebuild, ObservationOriginAndReturnsFollowOptimizedPose) {
  VoxelGlobalMap map;
  startMap(map);
  auto scan = frame(1, 0., 3.F);
  scan.cloud_frame = scan.base_frame;
  scan.observation_origin = Eigen::Vector3d(1., 0., 0.);
  auto first = map.rebuild({scan}, trajectory(1, 1, 10.));
  ASSERT_TRUE(first.ok());
  ASSERT_TRUE(first.value->observations);
  ASSERT_EQ(first.value->observations->size(), 1U);
  EXPECT_DOUBLE_EQ(first.value->observations->front().origin.x(), 11.);
  EXPECT_FLOAT_EQ(first.value->observations->front().returns.points.front().x, 13.F);
  auto second = map.rebuild({scan}, trajectory(2, 1, 20.));
  ASSERT_TRUE(second.ok());
  EXPECT_DOUBLE_EQ(second.value->observations->front().origin.x(), 21.);
  EXPECT_FLOAT_EQ(second.value->observations->front().returns.points.front().x, 23.F);
  EXPECT_DOUBLE_EQ(first.value->observations->front().origin.x(), 11.);
}


TEST(GlobalMapRebuild, TransformOverflowPreservesPreviousSnapshot) {
  VoxelGlobalMap map;
  startMap(map);
  auto scan = frame(1, 0., 1.F);
  ASSERT_TRUE(map.rebuild({scan}, trajectory(1, 1, 0.)).ok());
  const auto previous = map.snapshot();
  auto result = map.rebuild({scan}, trajectory(2, 1, 1e40));
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidData);
  EXPECT_EQ(map.snapshot(), previous);
  scan.observation_origin = Eigen::Vector3d(1e308, 0., 0.);
  result = map.rebuild({scan}, trajectory(2, 1, 1e308));
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidData);
  EXPECT_EQ(map.snapshot(), previous);
}
