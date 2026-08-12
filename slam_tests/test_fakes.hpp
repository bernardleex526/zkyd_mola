#pragma once

#include <chrono>
#include <stdexcept>
#include <thread>
#include <utility>

#include "zkyd_mola/core/plugin.hpp"

namespace zkyd::test {

struct FakePluginControl {
  std::uint32_t api_version = kPluginApiVersion;
  Status configure_status = Status::okStatus();
  Status reset_status = Status::okStatus();
  Status start_status = Status::okStatus();
  Status stop_status = Status::okStatus();
  ModuleHealth module_health;
  bool throw_on_call = false;
  std::chrono::milliseconds delay{0};
  std::size_t configure_calls = 0;
  std::size_t reset_calls = 0;
  std::size_t start_calls = 0;
  std::size_t stop_calls = 0;

  void beforeCall() const {
    if (delay.count() > 0) {
      std::this_thread::sleep_for(delay);
    }
    if (throw_on_call) {
      throw std::runtime_error("injected fake plugin failure");
    }
  }
};

class FakeLoopDetector final : public LoopDetectorPlugin {
 public:
  FakePluginControl control;
  Status add_status = Status::okStatus();
  Result<std::vector<LoopCandidate>> detect_result =
      Result<std::vector<LoopCandidate>>::success({});
  std::vector<LocalMapFrame> frames;

  std::uint32_t apiVersion() const override { return control.api_version; }
  Status configure(const ParameterMap&) override {
    ++control.configure_calls;
    control.beforeCall();
    return control.configure_status;
  }
  Status resetSession() override {
    ++control.reset_calls;
    frames.clear();
    control.beforeCall();
    return control.reset_status;
  }
  Status start() override {
    ++control.start_calls;
    control.beforeCall();
    return control.start_status;
  }
  Status stop() override {
    ++control.stop_calls;
    control.beforeCall();
    return control.stop_status;
  }
  ModuleHealth health() const override { return control.module_health; }
  Status addFrame(const LocalMapFrame& frame) override {
    control.beforeCall();
    frames.push_back(frame);
    return add_status;
  }
  Result<std::vector<LoopCandidate>> detect(const LocalMapFrame&) override {
    control.beforeCall();
    return detect_result;
  }
};

class FakeRegistration final : public RegistrationPlugin {
 public:
  FakePluginControl control;
  Result<RegistrationResult> result =
      Result<RegistrationResult>::success(RegistrationResult{});
  std::size_t align_calls = 0;
  LocalMapFrame last_current;
  LocalSubmap last_candidate;
  Pose3D last_initial_guess;

  std::uint32_t apiVersion() const override { return control.api_version; }
  Status configure(const ParameterMap&) override {
    ++control.configure_calls;
    control.beforeCall();
    return control.configure_status;
  }
  Status resetSession() override {
    ++control.reset_calls;
    control.beforeCall();
    return control.reset_status;
  }
  Status start() override {
    ++control.start_calls;
    control.beforeCall();
    return control.start_status;
  }
  Status stop() override {
    ++control.stop_calls;
    control.beforeCall();
    return control.stop_status;
  }
  ModuleHealth health() const override { return control.module_health; }
  Result<RegistrationResult> align(const LocalMapFrame& current,
                                   const LocalSubmap& candidate,
                                   const Pose3D& initial_guess) override {
    ++align_calls;
    last_current = current;
    last_candidate = candidate;
    last_initial_guess = initial_guess;
    control.beforeCall();
    return result;
  }
};

class FakeBackend final : public BackendPlugin {
 public:
  FakePluginControl control;
  Status add_keyframe_status = Status::okStatus();
  Status add_constraint_status = Status::okStatus();
  Result<TrajectoryRevision> optimize_result =
      Result<TrajectoryRevision>::success(TrajectoryRevision{});
  std::vector<LocalMapFrame> keyframes;
  std::vector<RelativeConstraint> constraints;
  std::vector<std::thread::id> data_threads;

  std::uint32_t apiVersion() const override { return control.api_version; }
  Status configure(const ParameterMap&) override {
    ++control.configure_calls;
    control.beforeCall();
    return control.configure_status;
  }
  Status resetSession() override {
    ++control.reset_calls;
    keyframes.clear();
    constraints.clear();
    data_threads.clear();
    control.beforeCall();
    return control.reset_status;
  }
  Status start() override {
    ++control.start_calls;
    control.beforeCall();
    return control.start_status;
  }
  Status stop() override {
    ++control.stop_calls;
    control.beforeCall();
    return control.stop_status;
  }
  ModuleHealth health() const override { return control.module_health; }
  Status addKeyframe(const LocalMapFrame& frame) override {
    control.beforeCall();
    data_threads.push_back(std::this_thread::get_id());
    keyframes.push_back(frame);
    return add_keyframe_status;
  }
  Status addConstraint(const RelativeConstraint& constraint) override {
    control.beforeCall();
    data_threads.push_back(std::this_thread::get_id());
    constraints.push_back(constraint);
    return add_constraint_status;
  }
  Result<TrajectoryRevision> optimize() override {
    control.beforeCall();
    data_threads.push_back(std::this_thread::get_id());
    return optimize_result;
  }
};

class FakeGlobalMap final : public GlobalMapPlugin {
 public:
  FakePluginControl control;
  Result<MapRevision> rebuild_result =
      Result<MapRevision>::success(MapRevision{});
  std::size_t rebuild_calls = 0;
  std::vector<LocalMapFrame> last_frames;
  TrajectoryRevision last_trajectory;
  std::thread::id last_rebuild_thread;

  std::uint32_t apiVersion() const override { return control.api_version; }
  Status configure(const ParameterMap&) override {
    ++control.configure_calls;
    control.beforeCall();
    return control.configure_status;
  }
  Status resetSession() override {
    ++control.reset_calls;
    last_frames.clear();
    last_trajectory = TrajectoryRevision{};
    last_rebuild_thread = std::thread::id{};
    control.beforeCall();
    return control.reset_status;
  }
  Status start() override {
    ++control.start_calls;
    control.beforeCall();
    return control.start_status;
  }
  Status stop() override {
    ++control.stop_calls;
    control.beforeCall();
    return control.stop_status;
  }
  ModuleHealth health() const override { return control.module_health; }
  Result<MapRevision> rebuild(const std::vector<LocalMapFrame>& frames,
                              const TrajectoryRevision& trajectory) override {
    ++rebuild_calls;
    control.beforeCall();
    last_frames = frames;
    last_trajectory = trajectory;
    last_rebuild_thread = std::this_thread::get_id();
    return rebuild_result;
  }
};

class FakeMapProjection final : public MapProjectionPlugin {
 public:
  FakePluginControl control;
  Result<OccupancyGrid2D> project_result =
      Result<OccupancyGrid2D>::success(OccupancyGrid2D{});
  std::size_t project_calls = 0;
  MapRevision last_map;

  std::uint32_t apiVersion() const override { return control.api_version; }
  Status configure(const ParameterMap&) override {
    ++control.configure_calls;
    control.beforeCall();
    return control.configure_status;
  }
  Status resetSession() override {
    ++control.reset_calls;
    project_calls = 0;
    last_map = MapRevision{};
    control.beforeCall();
    return control.reset_status;
  }
  Status start() override {
    ++control.start_calls;
    control.beforeCall();
    return control.start_status;
  }
  Status stop() override {
    ++control.stop_calls;
    control.beforeCall();
    return control.stop_status;
  }
  ModuleHealth health() const override { return control.module_health; }
  Result<OccupancyGrid2D> project(const MapRevision& map) override {
    ++project_calls;
    last_map = map;
    control.beforeCall();
    Result<OccupancyGrid2D> result = project_result;
    if (result.ok() && result.value->revision_id == 0U) {
      result.value->revision_id = map.revision_id;
      result.value->frame_id = map.frame_id;
    }
    return result;
  }
};

}  // namespace zkyd::test
