#include <atomic>
#include <cstdint>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>
#include <utility>
#include <vector>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/ros/lmr_source_plugin.hpp"
#include "zkyd_mola/test_plugins/observability.hpp"

namespace zkyd::test_plugins {
namespace {

std::atomic<int> live_plugins{0};
std::mutex lifecycle_events_mutex;
std::vector<std::string> lifecycle_events;

void recordLifecycleEvent(const std::string& role, const char* operation) {
  std::lock_guard<std::mutex> lock(lifecycle_events_mutex);
  lifecycle_events.push_back(role + "." + operation);
}

class Lifecycle {
 public:
  explicit Lifecycle(std::string role) : role_(std::move(role)) {
    ++live_plugins;
  }
  ~Lifecycle() { --live_plugins; }

  Status configure(const ParameterMap&) {
    recordLifecycleEvent(role_, "configure");
    configured_ = true;
    return Status::okStatus();
  }

  Status resetSession() {
    recordLifecycleEvent(role_, "reset");
    if (!configured_ || active_) {
      return Status::error(ErrorCode::InvalidState, "test_plugin",
                           "resetSession", "invalid lifecycle state");
    }
    return Status::okStatus();
  }

  Status start() {
    recordLifecycleEvent(role_, "start");
    if (!configured_ || active_) {
      return Status::error(ErrorCode::InvalidState, "test_plugin", "start",
                           "invalid lifecycle state");
    }
    active_ = true;
    return Status::okStatus();
  }

  Status stop() {
    recordLifecycleEvent(role_, "stop");
    if (!active_) {
      return Status::error(ErrorCode::InvalidState, "test_plugin", "stop",
                           "invalid lifecycle state");
    }
    active_ = false;
    return Status::okStatus();
  }

  ModuleHealth health() const { return {}; }

 private:
  std::string role_;
  bool configured_ = false;
  bool active_ = false;
};

}  // namespace

int livePluginCount() noexcept { return live_plugins.load(); }

void resetLifecycleEvents() {
  std::lock_guard<std::mutex> lock(lifecycle_events_mutex);
  lifecycle_events.clear();
}

std::vector<std::string> lifecycleEvents() {
  std::lock_guard<std::mutex> lock(lifecycle_events_mutex);
  return lifecycle_events;
}

class TestSource final : public LmrSourcePlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status attachNode(rclcpp_lifecycle::LifecycleNode& node) override {
    node_ = &node;
    return Status::okStatus();
  }
  Status detachNode() override {
    node_ = nullptr;
    return Status::okStatus();
  }
  Status configure(const ParameterMap& parameters) override {
    const auto emit = parameters.find("emit_test_frames");
    if (emit != parameters.end()) {
      const auto* value = std::get_if<bool>(&emit->second);
      if (value == nullptr) {
        return Status::error(ErrorCode::InvalidConfig, "test_source",
                             "configure", "emit_test_frames must be bool");
      }
      emit_test_frames_ = *value;
    }
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override {
    const Status status = lifecycle_.start();
    if (!status.isOk() || !emit_test_frames_ || !callback_ ||
        node_ == nullptr) {
      return status;
    }
    const TimestampNs first_stamp = node_->now().nanoseconds();
    for (KeyframeId id = 1; id <= 2; ++id) {
      LocalMapFrame frame;
      frame.keyframe_id = id;
      frame.timestamp_ns =
          first_stamp + static_cast<TimestampNs>(id - 1) * 100'000'000LL;
      frame.odom_frame = "odom";
      frame.base_frame = "base_link";
      frame.cloud_frame = "body";
      frame.T_odom_base.t.x() = static_cast<double>(id);
      frame.local_cloud.points.push_back({0.5F, 0.0F, 0.0F, 1.0F});
      callback_(std::move(frame));
    }
    return status;
  }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Status setFrameCallback(FrameCallback callback) override {
    callback_ = std::move(callback);
    return Status::okStatus();
  }
  Pose3D baseToCloud() const override { return {}; }

 private:
  Lifecycle lifecycle_{"source"};
  rclcpp_lifecycle::LifecycleNode* node_ = nullptr;
  FrameCallback callback_;
  bool emit_test_frames_ = false;
};

class TestDetector : public LoopDetectorPlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override {
    const auto iterator = parameters.find("marker");
    if (iterator != parameters.end()) {
      const auto* marker = std::get_if<std::int64_t>(&iterator->second);
      if (marker == nullptr) {
        return Status::error(ErrorCode::InvalidConfig, "test_detector",
                             "configure", "marker must be int64");
      }
      marker_ = *marker;
    }
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Status addFrame(const LocalMapFrame&) override { return Status::okStatus(); }
  Result<std::vector<LoopCandidate>> detect(const LocalMapFrame&) override {
    LoopCandidate marker;
    marker.descriptor_score = static_cast<double>(marker_);
    return Result<std::vector<LoopCandidate>>::success({marker});
  }

 private:
  Lifecycle lifecycle_{"detector"};
  std::int64_t marker_ = 0;
};

class TestDetectorAlternate final : public TestDetector {};

class TestRegistration final : public RegistrationPlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override {
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Result<RegistrationResult> align(const LocalMapFrame&, const LocalSubmap&,
                                   const Pose3D&) override {
    RegistrationResult result;
    result.converged = true;
    result.overlap = 1.0;
    return Result<RegistrationResult>::success(result);
  }

 private:
  Lifecycle lifecycle_{"registration"};
};

class TestBackend : public BackendPlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override {
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override {
    keyframes_.clear();
    revision_ = 0;
    return lifecycle_.resetSession();
  }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Status addKeyframe(const LocalMapFrame& frame) override {
    keyframes_.push_back(frame);
    return Status::okStatus();
  }
  Status addConstraint(const RelativeConstraint&) override {
    return Status::okStatus();
  }
  Result<TrajectoryRevision> optimize() override {
    TrajectoryRevision result;
    result.revision_id = ++revision_;
    for (const LocalMapFrame& frame : keyframes_) {
      Pose3D pose = frame.T_odom_base;
      pose.t.x() += 100.0;
      result.T_map_base_by_keyframe.emplace(frame.keyframe_id, pose);
    }
    return Result<TrajectoryRevision>::success(result);
  }

 private:
  Lifecycle lifecycle_{"backend"};
  std::vector<LocalMapFrame> keyframes_;
  RevisionId revision_ = 0;
};

class BadApiBackend final : public TestBackend {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion + 1; }
};

class TestGlobalMap final : public GlobalMapPlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override {
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Result<MapRevision> rebuild(const std::vector<LocalMapFrame>& frames,
                              const TrajectoryRevision& trajectory) override {
    MapRevision result;
    result.revision_id = trajectory.revision_id;
    result.frame_id = "map";
    for (const LocalMapFrame& frame : frames) {
      const auto pose =
          trajectory.T_map_base_by_keyframe.find(frame.keyframe_id);
      if (pose == trajectory.T_map_base_by_keyframe.end()) {
        return Result<MapRevision>::failure(
            Status::error(ErrorCode::InvalidData, "test_global_map", "rebuild",
                          "trajectory pose is missing"));
      }
      for (PointXYZI point : frame.local_cloud.points) {
        point.x += static_cast<float>(pose->second.t.x());
        point.y += static_cast<float>(pose->second.t.y());
        point.z += static_cast<float>(pose->second.t.z());
        result.points.points.push_back(point);
      }
    }
    return Result<MapRevision>::success(result);
  }

 private:
  Lifecycle lifecycle_{"global_map"};
};

class TestProjection final : public MapProjectionPlugin {
 public:
  std::uint32_t apiVersion() const override { return kPluginApiVersion; }
  Status configure(const ParameterMap& parameters) override {
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Result<OccupancyGrid2D> project(const MapRevision& map) override {
    OccupancyGrid2D result;
    result.revision_id = map.revision_id;
    result.frame_id = map.frame_id;
    result.width = 1;
    result.height = 1;
    result.cells = {0};
    return Result<OccupancyGrid2D>::success(result);
  }

 private:
  Lifecycle lifecycle_{"projection"};
};

}  // namespace zkyd::test_plugins

PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestSource, zkyd::LmrSourcePlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestDetector,
                       zkyd::LoopDetectorPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestDetectorAlternate,
                       zkyd::LoopDetectorPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestRegistration,
                       zkyd::RegistrationPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestBackend, zkyd::BackendPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::BadApiBackend, zkyd::BackendPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestGlobalMap, zkyd::GlobalMapPlugin)
PLUGINLIB_EXPORT_CLASS(zkyd::test_plugins::TestProjection,
                       zkyd::MapProjectionPlugin)
