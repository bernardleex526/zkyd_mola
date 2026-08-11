#pragma once

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/engine/engine_config.hpp"
#include "zkyd_mola/engine/reorder_buffer.hpp"
#include "zkyd_mola/engine/session_state.hpp"

#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace zkyd {

enum class EngineState { Created, Configured, Inactive, Active, Finalized, Error };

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
  Engine() = default;
  ~Engine() noexcept;

  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  Status configure(const EngineConfig& config, PluginSet plugins);
  Status activate();
  Status feed(const LocalMapFrame& frame);
  Status flush();
  Status optimizeAndRebuild();
  Status deactivate();
  Status finalize();

  EngineState state() const noexcept { return state_; }
  const SessionState& sessionState() const noexcept { return session_state_; }
  PluginNames pluginNames() const;

 private:
  Status commitFrames(const std::vector<LocalMapFrame>& frames);

  EngineState state_ = EngineState::Created;
  EngineConfig config_;
  PluginSet plugins_;
  SessionState session_state_;
  ReorderBuffer reorder_buffer_;
  std::optional<LocalMapFrame> previous_committed_frame_;
  std::vector<LocalMapFrame> committed_frames_;
};

}  // namespace zkyd
