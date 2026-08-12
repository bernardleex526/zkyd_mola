#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/engine/bounded_queue.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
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

struct Engine::Runtime {
  Runtime() : loop_queue(1) {}

  BoundedQueue<std::function<void()>> loop_queue;
  std::thread loop_worker;
  mutable std::mutex mutex;
  std::condition_variable idle;
  std::size_t loop_outstanding = 0;
  bool running = false;
  std::vector<RelativeConstraint> pending_loop_constraints;
  EngineMetrics metrics;
};

Engine::Engine() : runtime_(std::make_unique<Runtime>()) {}

Engine::~Engine() noexcept {
  if (state_ == EngineState::Active) {
    static_cast<void>(deactivate());
  } else if (state_ == EngineState::Error) {
    stopLoopWorker();
    static_cast<void>(stopSlot(plugins_.projection));
    static_cast<void>(stopSlot(plugins_.global_map));
    static_cast<void>(stopSlot(plugins_.backend));
    static_cast<void>(stopSlot(plugins_.registration));
    static_cast<void>(stopSlot(plugins_.loop_detector));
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
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->metrics = EngineMetrics{};
    runtime_->pending_loop_constraints.clear();
    runtime_->loop_outstanding = 0;
  }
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

  try {
    startLoopWorker();
  } catch (const std::exception& exception) {
    for (auto iterator = rollback.rbegin(); iterator != rollback.rend();
         ++iterator) {
      (*iterator)();
    }
    return Status::error(ErrorCode::InternalError, "engine",
                         "startLoopWorker", exception.what());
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
  if (const Status status = commitFrames(reorder_buffer_.flush());
      !status.isOk()) {
    return status;
  }
  waitLoopIdle();
  return drainLoopConstraints();
}

Status Engine::commitFrames(const std::vector<LocalMapFrame>& frames) {
  if (const Status status = drainLoopConstraints(); !status.isOk()) {
    return status;
  }
  for (const LocalMapFrame& frame : frames) {
    Status status = invoke(plugins_.backend.name, "addKeyframe", [&]() {
      return plugins_.backend.plugin->addKeyframe(frame);
    });
    if (!status.isOk()) {
      recordBackendFailure(status);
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
        recordBackendFailure(status);
        return status;
      }
    }
    previous_committed_frame_ = frame;
    committed_frames_.push_back(frame);
    scheduleLoopQuery(frame);
  }
  return Status::okStatus();
}

Status Engine::drainLoopConstraints() {
  std::vector<RelativeConstraint> constraints;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    constraints.swap(runtime_->pending_loop_constraints);
  }
  for (const RelativeConstraint& constraint : constraints) {
    const Status status = invoke(plugins_.backend.name, "addConstraint", [&]() {
      return plugins_.backend.plugin->addConstraint(constraint);
    });
    if (!status.isOk()) {
      recordBackendFailure(status);
      return status;
    }
    ++session_state_.loop_constraints;
  }
  return Status::okStatus();
}

void Engine::scheduleLoopQuery(const LocalMapFrame& frame) {
  std::function<void()> task =
      [this, frame, history = committed_frames_]() mutable {
        try {
          processLoopQuery(std::move(frame), std::move(history));
        } catch (const std::exception& exception) {
          recordLoopFailure(
              Status::error(ErrorCode::InternalError,
                            plugins_.loop_detector.name, "loopWorker",
                            exception.what()),
              false);
        } catch (...) {
          recordLoopFailure(
              Status::error(ErrorCode::InternalError,
                            plugins_.loop_detector.name, "loopWorker",
                            "unknown loop worker exception"),
              false);
        }
      };

  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    if (runtime_->loop_outstanding >= config_.loop_queue_capacity) {
      ++runtime_->metrics.loop_query_dropped;
      return;
    }
    ++runtime_->loop_outstanding;
  }
  if (!runtime_->loop_queue.tryPush(std::move(task))) {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    --runtime_->loop_outstanding;
    ++runtime_->metrics.loop_query_dropped;
    runtime_->idle.notify_all();
  }
}

void Engine::processLoopQuery(LocalMapFrame frame,
                              std::vector<LocalMapFrame> history) {
  const auto timed_out = [this](const auto& started) {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - started)
               .count() > config_.plugin_deadline_ms;
  };

  const auto detect_started = std::chrono::steady_clock::now();
  auto detected = invokeResult<std::vector<LoopCandidate>>(
      plugins_.loop_detector.name, "detect", [&]() {
        return plugins_.loop_detector.plugin->detect(frame);
      });
  if (timed_out(detect_started)) {
    detected = Result<std::vector<LoopCandidate>>::failure(Status::error(
        ErrorCode::Timeout, plugins_.loop_detector.name, "detect",
        "plugin deadline exceeded"));
  }
  if (!detected.ok()) {
    recordLoopFailure(detected.status, false);
  } else {
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->metrics.loop_candidates += detected.value->size();
    }
    for (const LoopCandidate& candidate : *detected.value) {
      const auto candidate_frame =
          std::find_if(history.begin(), history.end(), [&](const auto& item) {
            return item.keyframe_id == candidate.keyframe_id;
          });
      if (candidate_frame == history.end() ||
          candidate.keyframe_id == frame.keyframe_id) {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        ++runtime_->metrics.loop_registration_rejected;
        continue;
      }

      LocalSubmap submap;
      submap.anchor_keyframe_id = candidate.keyframe_id;
      submap.member_keyframes.push_back(candidate.keyframe_id);
      submap.points_in_anchor_frame = candidate_frame->local_cloud;

      const auto registration_started = std::chrono::steady_clock::now();
      auto registration = invokeResult<RegistrationResult>(
          plugins_.registration.name, "align", [&]() {
            return plugins_.registration.plugin->align(
                frame, submap, candidate.initial_guess);
          });
      if (timed_out(registration_started)) {
        registration = Result<RegistrationResult>::failure(Status::error(
            ErrorCode::Timeout, plugins_.registration.name, "align",
            "plugin deadline exceeded"));
      }
      if (!registration.ok()) {
        recordLoopFailure(registration.status, true);
        continue;
      }

      const RegistrationResult& result = *registration.value;
      const bool quality_valid =
          result.converged && std::isfinite(result.fitness) &&
          result.fitness <= config_.loop_max_fitness &&
          std::isfinite(result.overlap) &&
          result.overlap >= config_.loop_min_overlap &&
          result.overlap <= 1.0 &&
          validatePose(result.T_candidate_current).isOk() &&
          validateInformation(result.information).isOk();
      if (!quality_valid) {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        ++runtime_->metrics.loop_registration_rejected;
        continue;
      }

      RelativeConstraint constraint;
      constraint.type = ConstraintType::Loop;
      constraint.from = candidate.keyframe_id;
      constraint.to = frame.keyframe_id;
      constraint.T_from_to = result.T_candidate_current;
      constraint.information = result.information;
      constraint.score = candidate.descriptor_score;
      if (!validateConstraint(constraint).isOk()) {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        ++runtime_->metrics.loop_registration_rejected;
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        runtime_->pending_loop_constraints.push_back(std::move(constraint));
      }
      break;
    }
  }

  const auto add_started = std::chrono::steady_clock::now();
  Status add_status = invoke(plugins_.loop_detector.name, "addFrame", [&]() {
    return plugins_.loop_detector.plugin->addFrame(frame);
  });
  if (timed_out(add_started)) {
    add_status = Status::error(ErrorCode::Timeout,
                               plugins_.loop_detector.name, "addFrame",
                               "plugin deadline exceeded");
  }
  if (!add_status.isOk()) {
    recordLoopFailure(add_status, false);
  }
}

void Engine::startLoopWorker() {
  runtime_->loop_queue.reset(config_.loop_queue_capacity);
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->running = true;
  }
  runtime_->loop_worker = std::thread([this]() {
    while (auto task = runtime_->loop_queue.waitPop()) {
      (*task)();
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      if (runtime_->loop_outstanding > 0U) {
        --runtime_->loop_outstanding;
      }
      runtime_->idle.notify_all();
    }
  });
}

void Engine::waitLoopIdle() {
  std::unique_lock<std::mutex> lock(runtime_->mutex);
  runtime_->idle.wait(lock,
                      [this]() { return runtime_->loop_outstanding == 0U; });
}

void Engine::stopLoopWorker() {
  bool running = false;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    running = runtime_->running;
  }
  if (!running) {
    return;
  }
  waitLoopIdle();
  runtime_->loop_queue.close();
  if (runtime_->loop_worker.joinable()) {
    runtime_->loop_worker.join();
  }
  std::lock_guard<std::mutex> lock(runtime_->mutex);
  runtime_->running = false;
}

void Engine::recordLoopFailure(const Status& status, bool registration) {
  std::lock_guard<std::mutex> lock(runtime_->mutex);
  if (registration) {
    runtime_->metrics.registration_health = HealthState::Degraded;
  } else {
    runtime_->metrics.detector_health = HealthState::Degraded;
  }
  if (runtime_->metrics.last_error.isOk()) {
    runtime_->metrics.last_error = status;
  }
}

void Engine::recordBackendFailure(const Status& status) {
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->metrics.backend_health = HealthState::Error;
    runtime_->metrics.last_error = status;
  }
  state_ = EngineState::Error;
}

Status Engine::optimizeAndRebuild() {
  if (state_ != EngineState::Active) {
    return invalidState("optimizeAndRebuild");
  }
  waitLoopIdle();
  if (const Status status = drainLoopConstraints(); !status.isOk()) {
    return status;
  }
  auto trajectory = invokeResult<TrajectoryRevision>(
      plugins_.backend.name, "optimize",
      [&]() { return plugins_.backend.plugin->optimize(); });
  if (!trajectory.ok()) {
    recordBackendFailure(trajectory.status);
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
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->metrics.global_map_health = HealthState::Error;
    runtime_->metrics.last_error = map.status;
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
  stopLoopWorker();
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

EngineMetrics Engine::metrics() const {
  std::lock_guard<std::mutex> lock(runtime_->mutex);
  return runtime_->metrics;
}

}  // namespace zkyd
