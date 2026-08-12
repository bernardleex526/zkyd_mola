#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "test_fakes.hpp"
#include "zkyd_mola/engine/engine.hpp"

using namespace zkyd;
using namespace zkyd::test;

namespace {

struct PluginFixture {
  std::shared_ptr<FakeLoopDetector> detector =
      std::make_shared<FakeLoopDetector>();
  std::shared_ptr<FakeRegistration> registration =
      std::make_shared<FakeRegistration>();
  std::shared_ptr<FakeBackend> backend = std::make_shared<FakeBackend>();
  std::shared_ptr<FakeGlobalMap> global_map = std::make_shared<FakeGlobalMap>();
  std::shared_ptr<FakeMapProjection> projection =
      std::make_shared<FakeMapProjection>();

  PluginSet set(const std::string& prefix = "test") const {
    PluginSet plugins;
    plugins.loop_detector = {prefix + "_detector", {}, detector};
    plugins.registration = {prefix + "_registration", {}, registration};
    plugins.backend = {prefix + "_backend", {}, backend};
    plugins.global_map = {prefix + "_map", {}, global_map};
    plugins.projection = {prefix + "_projection", {}, projection};
    return plugins;
  }
};

LocalMapFrame validFrame(KeyframeId id = 1, TimestampNs timestamp = 100) {
  LocalMapFrame frame;
  frame.keyframe_id = id;
  frame.timestamp_ns = timestamp;
  frame.odom_frame = "odom";
  frame.base_frame = "base_link";
  frame.cloud_frame = "lidar";
  frame.local_cloud.points.push_back({1.0F, 0.0F, 0.0F, 1.0F});
  return frame;
}

}  // namespace

TEST(EngineLifecycle, RejectsOperationsBeforeConfigurationWithoutCrashing) {
  Engine engine;

  EXPECT_EQ(engine.state(), EngineState::Created);
  EXPECT_EQ(engine.activate().code, ErrorCode::InvalidState);
  EXPECT_EQ(engine.feed(validFrame()).code, ErrorCode::InvalidState);
  EXPECT_EQ(engine.deactivate().code, ErrorCode::InvalidState);
}

TEST(EngineLifecycle, ConfiguresActivatesAndDeactivatesAllPlugins) {
  Engine engine;
  PluginFixture plugins;

  ASSERT_TRUE(engine.configure(EngineConfig{}, plugins.set()).isOk());
  EXPECT_EQ(engine.state(), EngineState::Inactive);
  ASSERT_TRUE(engine.activate().isOk());
  EXPECT_EQ(engine.state(), EngineState::Active);
  ASSERT_TRUE(engine.feed(validFrame()).isOk());
  EXPECT_EQ(engine.sessionState().accepted_frames, 1u);
  ASSERT_TRUE(engine.deactivate().isOk());
  EXPECT_EQ(engine.state(), EngineState::Inactive);

  EXPECT_EQ(plugins.detector->control.configure_calls, 1u);
  EXPECT_EQ(plugins.detector->control.reset_calls, 1u);
  EXPECT_EQ(plugins.detector->control.start_calls, 1u);
  EXPECT_EQ(plugins.detector->control.stop_calls, 1u);
  EXPECT_EQ(plugins.backend->control.reset_calls, 1u);
  EXPECT_EQ(plugins.global_map->control.stop_calls, 1u);
}

TEST(EngineLifecycle, NewActivationResetsSessionStateAndPluginData) {
  Engine engine;
  PluginFixture plugins;
  ASSERT_TRUE(engine.configure(EngineConfig{}, plugins.set()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(validFrame()).isOk());
  ASSERT_TRUE(plugins.detector->addFrame(validFrame()).isOk());
  ASSERT_EQ(plugins.detector->frames.size(), 1u);
  ASSERT_TRUE(engine.deactivate().isOk());

  ASSERT_TRUE(engine.activate().isOk());

  EXPECT_EQ(engine.sessionState().accepted_frames, 0u);
  EXPECT_EQ(engine.sessionState().trajectory_revision, 0u);
  EXPECT_EQ(engine.sessionState().map_revision, 0u);
  EXPECT_EQ(engine.sessionState().loop_constraints, 0u);
  EXPECT_EQ(engine.sessionState().late_frame_dropped, 0u);
  EXPECT_TRUE(plugins.detector->frames.empty());
  EXPECT_EQ(plugins.detector->control.reset_calls, 2u);
}

TEST(EngineLifecycle, InactiveResetClearsSessionAndRejectsActiveReset) {
  Engine engine;
  PluginFixture plugins;
  ASSERT_TRUE(engine.configure(EngineConfig{}, plugins.set()).isOk());
  ASSERT_TRUE(engine.activate().isOk());
  ASSERT_TRUE(engine.feed(validFrame()).isOk());
  EXPECT_EQ(engine.resetSession().code, ErrorCode::InvalidState);
  ASSERT_TRUE(engine.deactivate().isOk());

  ASSERT_TRUE(engine.resetSession().isOk());

  EXPECT_EQ(engine.state(), EngineState::Inactive);
  EXPECT_EQ(engine.sessionState().accepted_frames, 0U);
  const EngineOutputSnapshot snapshot = engine.outputSnapshot();
  EXPECT_EQ(snapshot.session_state.accepted_frames, 0U);
  EXPECT_TRUE(snapshot.committed_frames.empty());
  EXPECT_FALSE(snapshot.trajectory.has_value());
  EXPECT_FALSE(snapshot.map.has_value());
  EXPECT_FALSE(snapshot.occupancy.has_value());
  EXPECT_EQ(plugins.detector->control.reset_calls, 2U);
  EXPECT_EQ(plugins.backend->control.reset_calls, 2U);
}

TEST(EngineLifecycle, FailedReconfigurationKeepsPreviousPluginSet) {
  Engine engine;
  PluginFixture original;
  ASSERT_TRUE(
      engine.configure(EngineConfig{}, original.set("original")).isOk());

  PluginFixture rejected;
  rejected.registration->control.configure_status = Status::error(
      ErrorCode::InvalidConfig, "", "", "bad registration config");
  const Status status = engine.configure(EngineConfig{}, rejected.set("new"));

  EXPECT_EQ(status.code, ErrorCode::InvalidConfig);
  EXPECT_EQ(engine.pluginNames().registration, "original_registration");
  EXPECT_EQ(engine.pluginNames().backend, "original_backend");
  EXPECT_EQ(engine.state(), EngineState::Inactive);
  EXPECT_EQ(original.registration->control.stop_calls, 0u);
}

TEST(EngineLifecycle, RejectsPluginApiMismatchBeforeActivation) {
  Engine engine;
  PluginFixture plugins;
  plugins.backend->control.api_version = kPluginApiVersion + 1;

  const Status status = engine.configure(EngineConfig{}, plugins.set());

  EXPECT_EQ(status.code, ErrorCode::PluginApiMismatch);
  EXPECT_EQ(status.module_instance, "test_backend");
  EXPECT_EQ(engine.state(), EngineState::Created);
}

TEST(EngineLifecycle, AttributesThrownConfigureExceptionToPluginInstance) {
  Engine engine;
  PluginFixture plugins;
  plugins.detector->control.throw_on_call = true;

  const Status status = engine.configure(EngineConfig{}, plugins.set());

  EXPECT_EQ(status.code, ErrorCode::InternalError);
  EXPECT_EQ(status.module_instance, "test_detector");
  EXPECT_EQ(status.operation, "configure");
  EXPECT_NE(status.message.find("injected fake plugin failure"),
            std::string::npos);
}
