#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/engine/engine_config.hpp"
#include "zkyd_mola/engine/metrics.hpp"
#include "zkyd_mola/engine/outputs.hpp"
#include "zkyd_mola/engine/reorder_buffer.hpp"
#include "zkyd_mola/engine/session_state.hpp"

namespace zkyd {

enum class EngineState {
  Created,
  Configured,
  Inactive,
  Active,
  Finalized,
  Error
};

template <typename Plugin>
struct PluginInstance {
  std::string name;
  ParameterMap parameters;
  std::shared_ptr<Plugin> plugin;
};

struct PluginSet {
  PluginInstance<LoopDetectorPlugin> loop_detector;
  PluginInstance<RegistrationPlugin> registration;
  PluginInstance<BackendPlugin> backend;
  PluginInstance<GlobalMapPlugin> global_map;
  PluginInstance<MapProjectionPlugin> projection;
};

struct PluginNames {
  std::string loop_detector;
  std::string registration;
  std::string backend;
  std::string global_map;
  std::string projection;
};

class Engine {
 public:
  Engine();
  ~Engine() noexcept;

  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  Status configure(const EngineConfig& config, PluginSet plugins);
  Status activate();
  Status feed(const LocalMapFrame& frame);
  Status flush();
  Status optimizeAndRebuild();
  Status deactivate();
  Status resetSession();
  Status finalize();

  EngineState state() const noexcept { return state_; }
  const SessionState& sessionState() const noexcept { return session_state_; }
  EngineMetrics metrics() const;
  EngineOutputSnapshot outputSnapshot() const;
  PluginNames pluginNames() const;

 private:
  Status commitFrames(const std::vector<LocalMapFrame>& frames);
  Status drainLoopConstraints();
  void scheduleLoopQuery(const LocalMapFrame& frame);
  void processLoopQuery(LocalMapFrame frame,
                        std::vector<LocalMapFrame> history);
  void startLoopWorker();
  void waitLoopIdle();
  void stopLoopWorker();
  void startBackendWorker();
  void stopBackendWorker();
  void startMapWorker();
  void stopMapWorker();
  Status executeBackendStatus(std::string operation_name,
                              std::function<Status()> operation);
  Result<TrajectoryRevision> executeBackendOptimize();
  Result<MapRevision> executeMapRebuild(std::vector<LocalMapFrame> frames,
                                        TrajectoryRevision trajectory);
  Result<OccupancyGrid2D> executeMapProjection(MapRevision map);
  void recordLoopFailure(const Status& status, bool registration);
  void recordBackendFailure(const Status& status);
  void recordUnrecoverableTimeout(const Status& status);

  EngineState state_ = EngineState::Created;
  EngineConfig config_;
  PluginSet plugins_;
  SessionState session_state_;
  ReorderBuffer reorder_buffer_;
  std::optional<LocalMapFrame> previous_committed_frame_;
  std::vector<LocalMapFrame> committed_frames_;
  struct Runtime;
  std::shared_ptr<Runtime> runtime_;
};

}  // namespace zkyd
