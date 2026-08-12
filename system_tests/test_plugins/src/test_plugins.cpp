#include <atomic>
#include <cstdint>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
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
    return lifecycle_.configure(parameters);
  }
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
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
  Status resetSession() override { return lifecycle_.resetSession(); }
  Status start() override { return lifecycle_.start(); }
  Status stop() override { return lifecycle_.stop(); }
  ModuleHealth health() const override { return lifecycle_.health(); }
  Status addKeyframe(const LocalMapFrame&) override {
    return Status::okStatus();
  }
  Status addConstraint(const RelativeConstraint&) override {
    return Status::okStatus();
  }
  Result<TrajectoryRevision> optimize() override {
    TrajectoryRevision result;
    result.revision_id = 1;
    return Result<TrajectoryRevision>::success(result);
  }

 private:
  Lifecycle lifecycle_{"backend"};
};

class BadApiBackend final : public TestBackend {
 public:
  std::uint32_t apiVersion() const override { return 2; }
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
  Result<MapRevision> rebuild(const std::vector<LocalMapFrame>&,
                              const TrajectoryRevision& trajectory) override {
    MapRevision result;
    result.revision_id = trajectory.revision_id;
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
