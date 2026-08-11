#include "zkyd_mola/engine/engine.hpp"

#include <exception>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace zkyd {
namespace {

Status invalidState(const char* operation) {
  return Status::error(ErrorCode::InvalidState, "engine", operation,
                       "operation is not valid in the current state");
}

Status annotate(Status status, const std::string& module,
                const std::string& operation) {
  if (status.isOk()) {
    return status;
  }
  if (status.module_instance.empty()) {
    status.module_instance = module;
  }
  if (status.operation.empty()) {
    status.operation = operation;
  }
  return status;
}

template <typename Function>
Status invoke(const std::string& module, const std::string& operation,
              Function&& function) {
  try {
    return annotate(std::forward<Function>(function)(), module, operation);
  } catch (const std::exception& exception) {
    return Status::error(ErrorCode::InternalError, module, operation,
                         exception.what());
  } catch (...) {
    return Status::error(ErrorCode::InternalError, module, operation,
                         "unknown plugin exception");
  }
}

template <typename Value, typename Function>
Result<Value> invokeResult(const std::string& module,
                           const std::string& operation,
                           Function&& function) {
  try {
    Result<Value> result = std::forward<Function>(function)();
    result.status = annotate(std::move(result.status), module, operation);
    return result;
  } catch (const std::exception& exception) {
    return Result<Value>::failure(Status::error(
        ErrorCode::InternalError, module, operation, exception.what()));
  } catch (...) {
    return Result<Value>::failure(Status::error(
        ErrorCode::InternalError, module, operation,
        "unknown plugin exception"));
  }
}

template <typename Plugin>
Status validateSlot(const PluginInstance<Plugin>& instance) {
  if (instance.name.empty() || !instance.plugin) {
    return Status::error(ErrorCode::PluginNotFound, instance.name,
                         "configure", "plugin instance is missing");
  }
  if (instance.plugin->apiVersion() != kPluginApiVersion) {
    return Status::error(ErrorCode::PluginApiMismatch, instance.name,
                         "configure", "plugin API version mismatch");
  }
  return Status::okStatus();
}

template <typename Plugin>
Status configureSlot(const PluginInstance<Plugin>& instance) {
  return invoke(instance.name, "configure", [&instance]() {
    return instance.plugin->configure(instance.parameters);
  });
}

template <typename Plugin>
Status resetSlot(const PluginInstance<Plugin>& instance) {
  return invoke(instance.name, "resetSession",
                [&instance]() { return instance.plugin->resetSession(); });
}

template <typename Plugin>
Status startSlot(const PluginInstance<Plugin>& instance) {
  return invoke(instance.name, "start",
                [&instance]() { return instance.plugin->start(); });
}

template <typename Plugin>
Status stopSlot(const PluginInstance<Plugin>& instance) {
  return invoke(instance.name, "stop",
                [&instance]() { return instance.plugin->stop(); });
}

}  // namespace

Engine::~Engine() noexcept {
  if (state_ == EngineState::Active) {
    static_cast<void>(deactivate());
  }
}

Status Engine::configure(const EngineConfig& config, PluginSet plugins) {
  if (state_ != EngineState::Created && state_ != EngineState::Inactive) {
    return invalidState("configure");
  }
  if (const Status status = validateEngineConfig(config); !status.isOk()) {
    return status;
  }

  if (const Status status = validateSlot(plugins.loop_detector);
      !status.isOk()) {
    return status;
  }
  if (const Status status = validateSlot(plugins.registration);
      !status.isOk()) {
    return status;
  }
  if (const Status status = validateSlot(plugins.backend); !status.isOk()) {
    return status;
  }
  if (const Status status = validateSlot(plugins.global_map); !status.isOk()) {
    return status;
  }
  if (const Status status = validateSlot(plugins.projection); !status.isOk()) {
    return status;
  }

  if (const Status status = configureSlot(plugins.loop_detector);
      !status.isOk()) {
    return status;
  }
  if (const Status status = configureSlot(plugins.registration);
      !status.isOk()) {
    return status;
  }
  if (const Status status = configureSlot(plugins.backend); !status.isOk()) {
    return status;
  }
  if (const Status status = configureSlot(plugins.global_map); !status.isOk()) {
    return status;
  }
  if (const Status status = configureSlot(plugins.projection); !status.isOk()) {
    return status;
  }

  config_ = config;
  plugins_ = std::move(plugins);
  state_ = EngineState::Inactive;
  return Status::okStatus();
}

Status Engine::activate() {
  if (state_ != EngineState::Inactive) {
    return invalidState("activate");
  }

  session_state_ = SessionState{};
  reorder_buffer_.reset(config_.max_lateness_ns);
  previous_committed_frame_.reset();
  committed_frames_.clear();
  if (const Status status = resetSlot(plugins_.loop_detector); !status.isOk()) {
    return status;
  }
  if (const Status status = resetSlot(plugins_.registration); !status.isOk()) {
    return status;
  }
  if (const Status status = resetSlot(plugins_.backend); !status.isOk()) {
    return status;
  }
  if (const Status status = resetSlot(plugins_.global_map); !status.isOk()) {
    return status;
  }
  if (const Status status = resetSlot(plugins_.projection); !status.isOk()) {
    return status;
  }

  std::vector<std::function<void()>> rollback;
  const auto start = [&rollback](const auto& instance) -> Status {
    const Status status = startSlot(instance);
    if (status.isOk()) {
      rollback.emplace_back([instance]() {
        static_cast<void>(stopSlot(instance));
      });
    }
    return status;
  };

  Status status = start(plugins_.loop_detector);
  if (status.isOk()) status = start(plugins_.registration);
  if (status.isOk()) status = start(plugins_.backend);
  if (status.isOk()) status = start(plugins_.global_map);
  if (status.isOk()) status = start(plugins_.projection);
  if (!status.isOk()) {
    for (auto iterator = rollback.rbegin(); iterator != rollback.rend();
         ++iterator) {
      (*iterator)();
    }
    return status;
  }

  state_ = EngineState::Active;
  return Status::okStatus();
}

Status Engine::feed(const LocalMapFrame& frame) {
  if (state_ != EngineState::Active) {
    return invalidState("feed");
  }
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return status;
  }
  auto result = reorder_buffer_.push(frame);
  if (!result.ok()) {
    if (result.status.operation == "rejectLateFrame") {
      ++session_state_.late_frame_dropped;
    } else if (result.status.operation == "rejectDuplicateFrame") {
      ++session_state_.duplicate_frames_rejected;
    }
    return result.status;
  }
  ++session_state_.accepted_frames;
  return commitFrames(*result.value);
}

Status Engine::flush() {
  if (state_ != EngineState::Active) {
    return invalidState("flush");
  }
  return commitFrames(reorder_buffer_.flush());
}

Status Engine::commitFrames(const std::vector<LocalMapFrame>& frames) {
  for (const LocalMapFrame& frame : frames) {
    Status status = invoke(plugins_.backend.name, "addKeyframe", [&]() {
      return plugins_.backend.plugin->addKeyframe(frame);
    });
    if (!status.isOk()) {
      return status;
    }

    if (previous_committed_frame_.has_value()) {
      RelativeConstraint constraint;
      constraint.type = ConstraintType::Odometry;
      constraint.from = previous_committed_frame_->keyframe_id;
      constraint.to = frame.keyframe_id;
      constraint.T_from_to =
          frame.T_odom_base.relativeTo(previous_committed_frame_->T_odom_base);
      status = invoke(plugins_.backend.name, "addConstraint", [&]() {
        return plugins_.backend.plugin->addConstraint(constraint);
      });
      if (!status.isOk()) {
        return status;
      }
    }
    previous_committed_frame_ = frame;
    committed_frames_.push_back(frame);
  }
  return Status::okStatus();
}

Status Engine::optimizeAndRebuild() {
  if (state_ != EngineState::Active) {
    return invalidState("optimizeAndRebuild");
  }
  auto trajectory = invokeResult<TrajectoryRevision>(
      plugins_.backend.name, "optimize",
      [&]() { return plugins_.backend.plugin->optimize(); });
  if (!trajectory.ok()) {
    return trajectory.status;
  }
  if (trajectory.value->revision_id == session_state_.trajectory_revision) {
    return Status::okStatus();
  }
  if (trajectory.value->revision_id < session_state_.trajectory_revision) {
    return Status::error(ErrorCode::InvalidData, plugins_.backend.name,
                         "optimize", "trajectory revision regressed");
  }

  session_state_.trajectory_revision = trajectory.value->revision_id;
  auto map = invokeResult<MapRevision>(
      plugins_.global_map.name, "rebuild", [&]() {
        return plugins_.global_map.plugin->rebuild(committed_frames_,
                                                   *trajectory.value);
      });
  if (!map.ok()) {
    return map.status;
  }
  if (map.value->revision_id != trajectory.value->revision_id) {
    return Status::error(ErrorCode::InvalidData, plugins_.global_map.name,
                         "rebuild",
                         "map revision does not match trajectory revision");
  }
  session_state_.map_revision = map.value->revision_id;
  return Status::okStatus();
}

Status Engine::deactivate() {
  if (state_ != EngineState::Active) {
    return invalidState("deactivate");
  }

  Status first_error = flush();
  const auto stop = [&first_error](const auto& instance) {
    const Status status = stopSlot(instance);
    if (first_error.isOk() && !status.isOk()) {
      first_error = status;
    }
  };
  stop(plugins_.projection);
  stop(plugins_.global_map);
  stop(plugins_.backend);
  stop(plugins_.registration);
  stop(plugins_.loop_detector);

  state_ = first_error.isOk() ? EngineState::Inactive : EngineState::Error;
  return first_error;
}

Status Engine::finalize() {
  if (state_ != EngineState::Created && state_ != EngineState::Inactive) {
    return invalidState("finalize");
  }
  plugins_ = PluginSet{};
  state_ = EngineState::Finalized;
  return Status::okStatus();
}

PluginNames Engine::pluginNames() const {
  return {plugins_.loop_detector.name, plugins_.registration.name,
          plugins_.backend.name, plugins_.global_map.name,
          plugins_.projection.name};
}

}  // namespace zkyd
