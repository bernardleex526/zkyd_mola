#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "test_fakes.hpp"
#include "zkyd_mola/engine/bounded_queue.hpp"
#include "zkyd_mola/engine/engine.hpp"

using namespace zkyd;
using namespace zkyd::test;

namespace {

LocalMapFrame frame(KeyframeId id) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = static_cast<TimestampNs>(id * 1'000'000);
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "lidar";
  result.local_cloud.points.push_back({1.0F, 0.0F, 1.0F, 1.0F});
  return result;
}

TrajectoryRevision trajectory(RevisionId revision, KeyframeId id) {
  TrajectoryRevision result;
  result.revision_id = revision;
  result.T_map_base_by_keyframe.emplace(id, Pose3D{});
  return result;
}

struct IsolationFixture {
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

EngineConfig immediateConfig() {
  EngineConfig config;
  config.max_lateness_ns = 0;
  return config;
}

}  // namespace

TEST(FailureIsolation, BoundedQueueRefusesPushWhenFull) {
  BoundedQueue<int> queue(1);
  EXPECT_EQ(queue.size(), 0U);
  EXPECT_TRUE(queue.tryPush(1));
  EXPECT_EQ(queue.size(), 1U);
  EXPECT_FALSE(queue.tryPush(2));
  ASSERT_TRUE(queue.tryPop().has_value());
  EXPECT_EQ(queue.size(), 0U);
  EXPECT_TRUE(queue.tryPush(3));
}

TEST(FailureIsolation, FullLoopQueueDropsQueryButKeepsKeyframeChain) {
  Engine engine;
  IsolationFixture fixture;
  EngineConfig config = immediateConfig();
  config.loop_queue_capacity = 1;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  fixture.detector->control.delay = std::chrono::milliseconds(100);

  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.feed(frame(2)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  EXPECT_EQ(engine.metrics().loop_query_dropped, 1u);
  ASSERT_EQ(fixture.backend->keyframes.size(), 2u);
  ASSERT_EQ(fixture.backend->constraints.size(), 1u);
  EXPECT_EQ(fixture.backend->constraints.front().type,
            ConstraintType::Odometry);
}

TEST(FailureIsolation, DetectorExceptionDegradesLoopPathOnly) {
  Engine engine;
  IsolationFixture fixture;
  ASSERT_TRUE(engine.configure(immediateConfig(), fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  fixture.detector->control.throw_on_call = true;

  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.feed(frame(2)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  EXPECT_EQ(engine.state(), EngineState::Active);
  EXPECT_EQ(engine.metrics().detector_health, HealthState::Degraded);
  EXPECT_EQ(fixture.backend->keyframes.size(), 2u);
  EXPECT_EQ(fixture.backend->constraints.size(), 1u);
}

TEST(FailureIsolation, BackendExceptionMovesEngineToError) {
  Engine engine;
  IsolationFixture fixture;
  ASSERT_TRUE(engine.configure(immediateConfig(), fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  fixture.backend->control.throw_on_call = true;

  const Status status = engine.feed(frame(1));

  EXPECT_EQ(status.code, ErrorCode::InternalError);
  EXPECT_EQ(status.module_instance, "backend");
  EXPECT_EQ(status.operation, "addKeyframe");
  EXPECT_EQ(engine.state(), EngineState::Error);
  EXPECT_EQ(engine.metrics().backend_health, HealthState::Error);
}

TEST(FailureIsolation, GlobalMapExceptionKeepsLatestTrajectory) {
  Engine engine;
  IsolationFixture fixture;
  ASSERT_TRUE(engine.configure(immediateConfig(), fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.flush().isOk());
  fixture.backend->optimize_result =
      Result<TrajectoryRevision>::success(trajectory(1, 1));
  fixture.global_map->control.throw_on_call = true;

  const Status status = engine.optimizeAndRebuild();

  EXPECT_EQ(status.code, ErrorCode::InternalError);
  EXPECT_EQ(status.module_instance, "global_map");
  EXPECT_EQ(status.operation, "rebuild");
  EXPECT_EQ(engine.state(), EngineState::Active);
  EXPECT_EQ(engine.sessionState().trajectory_revision, 1u);
  EXPECT_EQ(engine.sessionState().map_revision, 0u);
  EXPECT_EQ(engine.metrics().global_map_health, HealthState::Error);
}

TEST(FailureIsolation, DeadlineErrorNamesPluginInstanceAndOperation) {
  Engine engine;
  IsolationFixture fixture;
  EngineConfig config = immediateConfig();
  config.plugin_deadline_ms = 20;
  ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  fixture.detector->control.delay = std::chrono::milliseconds(100);

  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  const auto flush_started = std::chrono::steady_clock::now();
  ASSERT_TRUE(engine.flush().isOk());
  const auto flush_elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - flush_started);
  const EngineMetrics metrics = engine.metrics();

  EXPECT_EQ(metrics.last_error.code, ErrorCode::Timeout);
  EXPECT_EQ(metrics.last_error.module_instance, "detector");
  EXPECT_EQ(metrics.last_error.operation, "detect");
  EXPECT_EQ(metrics.detector_health, HealthState::Degraded);
  EXPECT_LT(flush_elapsed, std::chrono::milliseconds(80));
}

TEST(FailureIsolation, BackendAndMapUseDedicatedExecutionContexts) {
  Engine engine;
  IsolationFixture fixture;
  ASSERT_TRUE(engine.configure(immediateConfig(), fixture.plugins()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  const std::thread::id caller = std::this_thread::get_id();
  ASSERT_TRUE(engine.feed(frame(1)).isOk());
  ASSERT_TRUE(engine.flush().isOk());

  fixture.backend->optimize_result =
      Result<TrajectoryRevision>::success(trajectory(1, 1));
  MapRevision map;
  map.revision_id = 1;
  fixture.global_map->rebuild_result = Result<MapRevision>::success(map);
  ASSERT_TRUE(engine.optimizeAndRebuild().isOk());

  ASSERT_FALSE(fixture.backend->data_threads.empty());
  const std::thread::id backend_thread = fixture.backend->data_threads.front();
  EXPECT_NE(backend_thread, caller);
  for (const std::thread::id observed : fixture.backend->data_threads) {
    EXPECT_EQ(observed, backend_thread);
  }
  EXPECT_NE(fixture.global_map->last_rebuild_thread, caller);
}

TEST(FailureIsolation, BackendDeadlineDoesNotBlockFeedOrDestruction) {
  IsolationFixture fixture;
  const auto started = std::chrono::steady_clock::now();
  {
    Engine engine;
    EngineConfig config = immediateConfig();
    config.plugin_deadline_ms = 20;
    ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
    ASSERT_TRUE(engine.activate().isOk());
    fixture.backend->control.delay = std::chrono::milliseconds(100);

    const Status status = engine.feed(frame(1));

    EXPECT_EQ(status.code, ErrorCode::Timeout);
    EXPECT_EQ(status.module_instance, "backend");
    EXPECT_EQ(status.operation, "addKeyframe");
    EXPECT_EQ(engine.state(), EngineState::Error);
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - started);
  EXPECT_LT(elapsed, std::chrono::milliseconds(150));
}

TEST(FailureIsolation, GlobalMapDeadlinePreservesTrajectoryAndDoesNotBlock) {
  IsolationFixture fixture;
  const auto started = std::chrono::steady_clock::now();
  {
    Engine engine;
    EngineConfig config = immediateConfig();
    config.plugin_deadline_ms = 20;
    ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
    ASSERT_TRUE(engine.activate().isOk());
    ASSERT_TRUE(engine.feed(frame(1)).isOk());
    ASSERT_TRUE(engine.flush().isOk());
    fixture.backend->optimize_result =
        Result<TrajectoryRevision>::success(trajectory(1, 1));
    fixture.global_map->control.delay = std::chrono::milliseconds(100);

    const Status status = engine.optimizeAndRebuild();

    EXPECT_EQ(status.code, ErrorCode::Timeout);
    EXPECT_EQ(status.module_instance, "global_map");
    EXPECT_EQ(status.operation, "rebuild");
    EXPECT_EQ(engine.state(), EngineState::Error);
    EXPECT_EQ(engine.sessionState().trajectory_revision, 1u);
    EXPECT_EQ(engine.sessionState().map_revision, 0u);
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - started);
  EXPECT_LT(elapsed, std::chrono::milliseconds(150));
}


TEST(FailureIsolation, ProjectionDeadlineNeverCallsStopOnRunningPlugin) {
  IsolationFixture fixture;
  const auto started = std::chrono::steady_clock::now();
  {
    Engine engine;
    auto config = immediateConfig();
    config.plugin_deadline_ms = 10;
    ASSERT_TRUE(engine.configure(config, fixture.plugins()).isOk());
    ASSERT_TRUE(engine.activate().isOk());
    ASSERT_TRUE(engine.feed(frame(1)).isOk());
    ASSERT_TRUE(engine.flush().isOk());
    fixture.backend->optimize_result =
        Result<TrajectoryRevision>::success(trajectory(1, 1));
    MapRevision map;
    map.revision_id = 1;
    fixture.global_map->rebuild_result = Result<MapRevision>::success(map);
    fixture.projection->control.delay = std::chrono::milliseconds(200);
    EXPECT_EQ(engine.optimizeAndRebuild().code, ErrorCode::Timeout);
  }
  EXPECT_EQ(fixture.projection->control.stop_calls, 0u);
  EXPECT_LT(std::chrono::steady_clock::now() - started, std::chrono::milliseconds(150));
}

TEST(FailureIsolation, DiagnosticUsesConfiguredInstanceNotImplementationLabel) {
  IsolationFixture fixture;
  fixture.detector->control.configure_status = Status::error(
      ErrorCode::InternalError, "internal_class_label", "configure", "failure");
  Engine engine;
  auto plugins = fixture.plugins();
  plugins.loop_detector.name = "robot_a_loop_detector";
  const auto status = engine.configure(immediateConfig(), plugins);
  EXPECT_EQ(status.module_instance, "robot_a_loop_detector");
}

namespace {
class ThrowingVersionDetector : public LoopDetectorPlugin {
 public:
  bool unknown = false;
  std::uint32_t apiVersion() const override {
    if (unknown) throw 17;
    throw std::runtime_error("version failed");
  }
  Status configure(const ParameterMap&) override { return Status::okStatus(); }
  Status resetSession() override { return Status::okStatus(); }
  Status start() override { return Status::okStatus(); }
  Status stop() override { return Status::okStatus(); }
  ModuleHealth health() const override { return {}; }
  Status addFrame(const LocalMapFrame&) override { return Status::okStatus(); }
  Result<std::vector<LoopCandidate>> detect(const LocalMapFrame&) override {
    return Result<std::vector<LoopCandidate>>::success({});
  }
};
}

TEST(FailureIsolation, VersionExceptionsCannotEscapeConfigure) {
  for (bool unknown : {false, true}) {
    IsolationFixture fixture;
    auto plugins = fixture.plugins();
    auto detector = std::make_shared<ThrowingVersionDetector>();
    detector->unknown = unknown;
    plugins.loop_detector.plugin = detector;
    Engine engine;
    Status status;
    ASSERT_NO_THROW(status = engine.configure(immediateConfig(), plugins));
    EXPECT_EQ(status.code, ErrorCode::InternalError);
    EXPECT_EQ(status.module_instance, "detector");
    EXPECT_EQ(status.operation, "apiVersion");
  }
}
