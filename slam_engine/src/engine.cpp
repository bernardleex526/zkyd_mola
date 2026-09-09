#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/core/uncertainty.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "zkyd_mola/engine/bounded_queue.hpp"
#include "zkyd_mola/engine/submap_builder.hpp"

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
  status.module_instance = module;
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
                           const std::string& operation, Function&& function) {
  try {
    Result<Value> result = std::forward<Function>(function)();
    result.status = annotate(std::move(result.status), module, operation);
    return result;
  } catch (const std::exception& exception) {
    return Result<Value>::failure(Status::error(
        ErrorCode::InternalError, module, operation, exception.what()));
  } catch (...) {
    return Result<Value>::failure(Status::error(ErrorCode::InternalError,
                                                module, operation,
                                                "unknown plugin exception"));
  }
}

template <typename Value>
struct DeadlineResult {
  Result<Value> result;
  std::shared_future<void> completion;
  bool timed_out = false;
};

template <typename Value>
DeadlineResult<Value> invokeResultWithDeadline(
    std::string module, std::string operation,
    std::chrono::milliseconds deadline,
    std::function<Result<Value>()> function) {
  auto result_promise = std::make_shared<std::promise<Result<Value>>>();
  std::future<Result<Value>> result_future = result_promise->get_future();
  auto completion_promise = std::make_shared<std::promise<void>>();
  std::shared_future<void> completion =
      completion_promise->get_future().share();
  std::thread([result_promise, completion_promise, module, operation,
               function = std::move(function)]() mutable {
    try {
      result_promise->set_value(function());
    } catch (const std::exception& exception) {
      result_promise->set_value(Result<Value>::failure(Status::error(
          ErrorCode::InternalError, module, operation, exception.what())));
    } catch (...) {
      result_promise->set_value(Result<Value>::failure(
          Status::error(ErrorCode::InternalError, module, operation,
                        "unknown deadline worker exception")));
    }
    completion_promise->set_value();
  }).detach();

  if (result_future.wait_for(deadline) != std::future_status::ready) {
    return {
        Result<Value>::failure(Status::error(
            ErrorCode::Timeout, module, operation, "plugin deadline exceeded")),
        std::move(completion), true};
  }
  return {result_future.get(), std::move(completion), false};
}

struct DeadlineStatus {
  Status status;
  std::shared_future<void> completion;
  bool timed_out = false;
};

DeadlineStatus invokeStatusWithDeadline(std::string module,
                                        std::string operation,
                                        std::chrono::milliseconds deadline,
                                        std::function<Status()> function) {
  auto result_promise = std::make_shared<std::promise<Status>>();
  std::future<Status> result_future = result_promise->get_future();
  auto completion_promise = std::make_shared<std::promise<void>>();
  std::shared_future<void> completion =
      completion_promise->get_future().share();
  std::thread([result_promise, completion_promise, module, operation,
               function = std::move(function)]() mutable {
    try {
      result_promise->set_value(function());
    } catch (const std::exception& exception) {
      result_promise->set_value(Status::error(ErrorCode::InternalError, module,
                                              operation, exception.what()));
    } catch (...) {
      result_promise->set_value(
          Status::error(ErrorCode::InternalError, module, operation,
                        "unknown deadline worker exception"));
    }
    completion_promise->set_value();
  }).detach();

  if (result_future.wait_for(deadline) != std::future_status::ready) {
    return {Status::error(ErrorCode::Timeout, module, operation,
                          "plugin deadline exceeded"),
            std::move(completion), true};
  }
  return {result_future.get(), std::move(completion), false};
}

template <typename Plugin>
Status validateSlot(const PluginInstance<Plugin>& instance) {
  if (instance.name.empty() || !instance.plugin) {
    return Status::error(ErrorCode::PluginNotFound, instance.name, "configure",
                         "plugin instance is missing");
  }
  return invoke(instance.name, "apiVersion", [&instance]() {
    if (instance.plugin->apiVersion() != kPluginApiVersion) {
      return Status::error(ErrorCode::PluginApiMismatch, instance.name,
                           "configure", "plugin API version mismatch");
    }
    return Status::okStatus();
  });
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

Status stopPlugins(const PluginSet& plugins, const std::string& timed_out_module,
                   Status first_error = Status::okStatus()) {
  const auto stop = [&](const auto& instance) {
    if (!instance.plugin || instance.name == timed_out_module) return;
    const auto status = stopSlot(instance);
    if (first_error.isOk() && !status.isOk()) first_error = status;
  };
  stop(plugins.projection);
  stop(plugins.global_map);
  stop(plugins.backend);
  stop(plugins.registration);
  stop(plugins.loop_detector);
  return first_error;
}

}  // namespace

struct Engine::Runtime {
  Runtime() : loop_queue(1), backend_queue(1), map_queue(1) {}

  BoundedQueue<std::function<void()>> loop_queue;
  BoundedQueue<std::function<void()>> backend_queue;
  BoundedQueue<std::function<void()>> map_queue;
  std::thread loop_worker;
  std::thread backend_worker;
  std::thread map_worker;
  std::shared_future<void> backend_worker_done;
  std::shared_future<void> map_worker_done;
  mutable std::mutex mutex;
  std::condition_variable idle;
  std::size_t loop_outstanding = 0;
  bool running = false;
  bool backend_running = false;
  bool map_running = false;
  std::vector<RelativeConstraint> pending_loop_constraints;
  std::vector<std::shared_future<void>> timed_out_calls;
  bool unrecoverable_timeout = false;
  std::string timed_out_module;
  bool lifecycle_stopped = false;
  EngineMetrics metrics;
  EngineOutputSnapshot output;
};

Engine::Engine() : runtime_(std::make_shared<Runtime>()) {}

Engine::~Engine() noexcept {
  if (state_ == EngineState::Active) {
    static_cast<void>(deactivate());
  } else if (state_ == EngineState::Error) {
    stopLoopWorker();
    stopMapWorker();
    stopBackendWorker();
    if (!runtime_->lifecycle_stopped) {
      static_cast<void>(stopPlugins(plugins_, runtime_->timed_out_module));
    }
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
    runtime_->output = EngineOutputSnapshot{};
    runtime_->pending_loop_constraints.clear();
    runtime_->timed_out_calls.clear();
    runtime_->unrecoverable_timeout = false;
    runtime_->timed_out_module.clear();
    runtime_->lifecycle_stopped = false;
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
      rollback.emplace_back(
          [instance]() { static_cast<void>(stopSlot(instance)); });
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
    startBackendWorker();
    startMapWorker();
    startLoopWorker();
  } catch (const std::exception& exception) {
    stopLoopWorker();
    stopMapWorker();
    stopBackendWorker();
    for (auto iterator = rollback.rbegin(); iterator != rollback.rend();
         ++iterator) {
      (*iterator)();
    }
    return Status::error(ErrorCode::InternalError, "engine", "startLoopWorker",
                         exception.what());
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
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->output.session_state = session_state_;
    }
    return result.status;
  }
  ++session_state_.accepted_frames;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->output.session_state = session_state_;
  }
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
    std::optional<RelativeConstraint> odometry_constraint;
    if (previous_committed_frame_.has_value()) {
      RelativeConstraint constraint;
      constraint.type = ConstraintType::Odometry;
      constraint.from = previous_committed_frame_->keyframe_id;
      constraint.to = frame.keyframe_id;
      constraint.T_from_to =
          frame.T_odom_base.relativeTo(previous_committed_frame_->T_odom_base);
      const auto information = relativeOdometryInformation(*previous_committed_frame_, frame);
      if (!information.ok()) {
        {
          std::lock_guard<std::mutex> lock(runtime_->mutex);
          runtime_->metrics.last_error = information.status;
        }
        state_ = EngineState::Error;
        return information.status;
      }
      constraint.information = *information.value;
      odometry_constraint = std::move(constraint);
    }
    const std::string backend_name = plugins_.backend.name;
    const auto backend = plugins_.backend.plugin;
    Status status =
        executeBackendStatus("addKeyframe", [backend, backend_name, frame]() {
          return invoke(backend_name, "addKeyframe",
                        [&]() { return backend->addKeyframe(frame); });
        });
    if (!status.isOk()) {
      recordBackendFailure(status);
      return status;
    }

    if (odometry_constraint) {
      status = executeBackendStatus(
          "addConstraint", [backend, backend_name, constraint = *odometry_constraint]() {
            return invoke(backend_name, "addConstraint",
                          [&]() { return backend->addConstraint(constraint); });
          });
      if (!status.isOk()) {
        recordBackendFailure(status);
        return status;
      }
    }
    previous_committed_frame_ = frame;
    committed_frames_.push_back(frame);
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->output.graph_dirty = true;
    }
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
    const std::string backend_name = plugins_.backend.name;
    const auto backend = plugins_.backend.plugin;
    const Status status = executeBackendStatus(
        "addConstraint", [backend, backend_name, constraint]() {
          return invoke(backend_name, "addConstraint",
                        [&]() { return backend->addConstraint(constraint); });
        });
    if (!status.isOk()) {
      recordBackendFailure(status);
      return status;
    }
    ++session_state_.loop_constraints;
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->output.accepted_loop_constraints.push_back(constraint);
      runtime_->output.session_state = session_state_;
    }
  }
  return Status::okStatus();
}

void Engine::scheduleLoopQuery(const LocalMapFrame& frame) {
  std::function<void()> task = [this, frame,
                                history = committed_frames_]() mutable {
    try {
      processLoopQuery(std::move(frame), std::move(history));
    } catch (const std::exception& exception) {
      recordLoopFailure(
          Status::error(ErrorCode::InternalError, plugins_.loop_detector.name,
                        "loopWorker", exception.what()),
          false);
    } catch (...) {
      recordLoopFailure(
          Status::error(ErrorCode::InternalError, plugins_.loop_detector.name,
                        "loopWorker", "unknown loop worker exception"),
          false);
    }
  };

  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    if (runtime_->unrecoverable_timeout) {
      ++runtime_->metrics.loop_query_dropped;
      return;
    }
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
  const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
  const std::string detector_name = plugins_.loop_detector.name;
  const auto detector = plugins_.loop_detector.plugin;
  auto detect_call = invokeResultWithDeadline<std::vector<LoopCandidate>>(
      detector_name, "detect", deadline, [detector, detector_name, frame]() {
        return invokeResult<std::vector<LoopCandidate>>(
            detector_name, "detect",
            [detector, frame]() { return detector->detect(frame); });
      });
  auto detected = std::move(detect_call.result);
  if (detect_call.timed_out) {
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->timed_out_calls.push_back(std::move(detect_call.completion));
      runtime_->unrecoverable_timeout = true;
      runtime_->timed_out_module = detector_name;
    }
    recordLoopFailure(detected.status, false);
    return;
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
        ++runtime_->metrics.loop_rejected_missing_history;
        continue;
      }

      auto built_submap = SubmapBuilder{5}.build(candidate, frame, history);
      if (!built_submap.ok()) {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        ++runtime_->metrics.loop_registration_rejected;
        ++runtime_->metrics.loop_rejected_submap;
        continue;
      }
      LocalSubmap submap = std::move(built_submap.value->submap);
      const Pose3D initial_guess = built_submap.value->initial_guess;

      const std::string registration_name = plugins_.registration.name;
      const auto registration_plugin = plugins_.registration.plugin;
      auto registration_call = invokeResultWithDeadline<RegistrationResult>(
          registration_name, "align", deadline,
          [registration_plugin, registration_name, frame, submap,
           initial_guess]() {
            return invokeResult<RegistrationResult>(
                registration_name, "align", [&]() {
                  return registration_plugin->align(frame, submap,
                                                    initial_guess);
                });
          });
      auto registration = std::move(registration_call.result);
      if (registration_call.timed_out) {
        {
          std::lock_guard<std::mutex> lock(runtime_->mutex);
          runtime_->timed_out_calls.push_back(
              std::move(registration_call.completion));
          runtime_->unrecoverable_timeout = true;
          runtime_->timed_out_module = registration_name;
        }
        recordLoopFailure(registration.status, true);
        break;
      }
      if (!registration.ok()) {
        recordLoopFailure(registration.status, true);
        continue;
      }

      const RegistrationResult& result = *registration.value;
      const double translation_deviation =
          (result.T_candidate_current.t - initial_guess.t).norm();
      const double rotation_deviation =
          result.T_candidate_current.q.angularDistance(initial_guess.q);
      enum class RejectReason {
        None,
        Fitness,
        Overlap,
        Translation,
        Rotation,
        Other,
      };
      RejectReason reject = RejectReason::None;
      if (!result.converged || !std::isfinite(result.fitness) ||
          !std::isfinite(result.overlap) || !std::isfinite(translation_deviation) ||
          !std::isfinite(rotation_deviation) ||
          !validatePose(result.T_candidate_current).isOk() ||
          !validateInformation(result.information).isOk()) {
        reject = RejectReason::Other;
      } else if (result.fitness > config_.loop_max_fitness) {
        reject = RejectReason::Fitness;
      } else if (result.overlap < config_.loop_min_overlap ||
                 result.overlap > 1.0) {
        reject = RejectReason::Overlap;
      } else if (translation_deviation > config_.loop_max_translation_deviation_m) {
        reject = RejectReason::Translation;
      } else if (rotation_deviation > config_.loop_max_rotation_deviation_rad) {
        reject = RejectReason::Rotation;
      }
      if (reject != RejectReason::None) {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        ++runtime_->metrics.loop_registration_rejected;
        switch (reject) {
          case RejectReason::Fitness:
            ++runtime_->metrics.loop_rejected_fitness;
            break;
          case RejectReason::Overlap:
            ++runtime_->metrics.loop_rejected_overlap;
            break;
          case RejectReason::Translation:
            ++runtime_->metrics.loop_rejected_translation;
            break;
          case RejectReason::Rotation:
            ++runtime_->metrics.loop_rejected_rotation;
            break;
          case RejectReason::Other:
          case RejectReason::None:
            ++runtime_->metrics.loop_rejected_other;
            break;
        }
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
        ++runtime_->metrics.loop_rejected_constraint;
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(runtime_->mutex);
        runtime_->pending_loop_constraints.push_back(std::move(constraint));
        runtime_->output.graph_dirty = true;
        std::fprintf(
            stderr,
            "[loop-accepted] to=%lld from=%lld tdev=%.4f rdev=%.4f "
            "fitness(rmse)=%.5f overlap=%.4f\n",
            static_cast<long long>(frame.keyframe_id),
            static_cast<long long>(candidate.keyframe_id), translation_deviation,
            rotation_deviation, result.fitness, result.overlap);
      }
      break;
    }
  }

  auto add_call = invokeStatusWithDeadline(
      detector_name, "addFrame", deadline, [detector, detector_name, frame]() {
        return invoke(detector_name, "addFrame", [detector, frame]() {
          return detector->addFrame(frame);
        });
      });
  Status add_status = std::move(add_call.status);
  if (add_call.timed_out) {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->timed_out_calls.push_back(std::move(add_call.completion));
    runtime_->unrecoverable_timeout = true;
    runtime_->timed_out_module = detector_name;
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

void Engine::startBackendWorker() {
  runtime_->backend_queue.reset(config_.backend_queue_capacity);
  auto completion = std::make_shared<std::promise<void>>();
  runtime_->backend_worker_done = completion->get_future().share();
  runtime_->backend_running = true;
  const auto runtime = runtime_;
  runtime_->backend_worker = std::thread([runtime, completion]() {
    try {
      while (auto task = runtime->backend_queue.waitPop()) {
        (*task)();
      }
    } catch (...) {
    }
    completion->set_value();
  });
}

void Engine::stopBackendWorker() {
  if (!runtime_->backend_running) {
    return;
  }
  runtime_->backend_queue.close();
  if (runtime_->backend_worker.joinable()) {
    const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
    if (runtime_->backend_worker_done.valid() &&
        runtime_->backend_worker_done.wait_for(deadline) ==
            std::future_status::ready) {
      runtime_->backend_worker.join();
    } else {
      recordUnrecoverableTimeout(
          Status::error(ErrorCode::Timeout, plugins_.backend.name, "stopWorker",
                        "backend worker did not stop before deadline"));
      runtime_->backend_worker.detach();
    }
  }
  runtime_->backend_running = false;
}

void Engine::startMapWorker() {
  runtime_->map_queue.reset(config_.map_queue_capacity);
  auto completion = std::make_shared<std::promise<void>>();
  runtime_->map_worker_done = completion->get_future().share();
  runtime_->map_running = true;
  const auto runtime = runtime_;
  runtime_->map_worker = std::thread([runtime, completion]() {
    try {
      while (auto task = runtime->map_queue.waitPop()) {
        (*task)();
      }
    } catch (...) {
    }
    completion->set_value();
  });
}

void Engine::stopMapWorker() {
  if (!runtime_->map_running) {
    return;
  }
  runtime_->map_queue.close();
  if (runtime_->map_worker.joinable()) {
    const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
    if (runtime_->map_worker_done.valid() &&
        runtime_->map_worker_done.wait_for(deadline) ==
            std::future_status::ready) {
      runtime_->map_worker.join();
    } else {
      recordUnrecoverableTimeout(Status::error(
          ErrorCode::Timeout, plugins_.global_map.name, "stopWorker",
          "map worker did not stop before deadline"));
      runtime_->map_worker.detach();
    }
  }
  runtime_->map_running = false;
}

Status Engine::executeBackendStatus(std::string operation_name,
                                    std::function<Status()> operation) {
  auto task =
      std::make_shared<std::packaged_task<Status()>>(std::move(operation));
  std::future<Status> result = task->get_future();
  if (!runtime_->backend_queue.tryPush([task]() { (*task)(); })) {
    return Status::error(ErrorCode::QueueFull, plugins_.backend.name, "enqueue",
                         "backend queue is full");
  }
  const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
  if (result.wait_for(deadline) != std::future_status::ready) {
    const Status timeout =
        Status::error(ErrorCode::Timeout, plugins_.backend.name,
                      std::move(operation_name), "plugin deadline exceeded");
    recordUnrecoverableTimeout(timeout);
    return timeout;
  }
  return result.get();
}

Result<TrajectoryRevision> Engine::executeBackendOptimize() {
  const std::string backend_name = plugins_.backend.name;
  const auto backend = plugins_.backend.plugin;
  auto task =
      std::make_shared<std::packaged_task<Result<TrajectoryRevision>()>>(
          [backend, backend_name]() {
            return invokeResult<TrajectoryRevision>(
                backend_name, "optimize",
                [&]() { return backend->optimize(); });
          });
  std::future<Result<TrajectoryRevision>> result = task->get_future();
  if (!runtime_->backend_queue.tryPush([task]() { (*task)(); })) {
    return Result<TrajectoryRevision>::failure(
        Status::error(ErrorCode::QueueFull, plugins_.backend.name, "enqueue",
                      "backend queue is full"));
  }
  const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
  if (result.wait_for(deadline) != std::future_status::ready) {
    const Status timeout =
        Status::error(ErrorCode::Timeout, backend_name, "optimize",
                      "plugin deadline exceeded");
    recordUnrecoverableTimeout(timeout);
    return Result<TrajectoryRevision>::failure(timeout);
  }
  return result.get();
}

Result<MapRevision> Engine::executeMapRebuild(std::vector<LocalMapFrame> frames,
                                              TrajectoryRevision trajectory) {
  const std::string map_name = plugins_.global_map.name;
  const auto global_map = plugins_.global_map.plugin;
  auto task = std::make_shared<std::packaged_task<Result<MapRevision>()>>(
      [global_map, map_name, frames = std::move(frames),
       trajectory = std::move(trajectory)]() {
        return invokeResult<MapRevision>(map_name, "rebuild", [&]() {
          return global_map->rebuild(frames, trajectory);
        });
      });
  std::future<Result<MapRevision>> result = task->get_future();
  if (!runtime_->map_queue.tryPush([task]() { (*task)(); })) {
    return Result<MapRevision>::failure(
        Status::error(ErrorCode::QueueFull, plugins_.global_map.name, "enqueue",
                      "map queue is full"));
  }
  const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
  if (result.wait_for(deadline) != std::future_status::ready) {
    const Status timeout = Status::error(ErrorCode::Timeout, map_name,
                                         "rebuild", "plugin deadline exceeded");
    recordUnrecoverableTimeout(timeout);
    return Result<MapRevision>::failure(timeout);
  }
  return result.get();
}

Result<OccupancyGrid2D> Engine::executeMapProjection(MapRevision map) {
  const std::string projection_name = plugins_.projection.name;
  const auto projection = plugins_.projection.plugin;
  auto task = std::make_shared<std::packaged_task<Result<OccupancyGrid2D>()>>(
      [projection, projection_name, map = std::move(map)]() {
        return invokeResult<OccupancyGrid2D>(projection_name, "project", [&]() {
          return projection->project(map);
        });
      });
  std::future<Result<OccupancyGrid2D>> result = task->get_future();
  if (!runtime_->map_queue.tryPush([task]() { (*task)(); })) {
    return Result<OccupancyGrid2D>::failure(Status::error(
        ErrorCode::QueueFull, projection_name, "enqueue", "map queue is full"));
  }
  const auto deadline = std::chrono::milliseconds(config_.plugin_deadline_ms);
  if (result.wait_for(deadline) != std::future_status::ready) {
    const Status timeout = Status::error(ErrorCode::Timeout, projection_name,
                                         "project", "plugin deadline exceeded");
    recordUnrecoverableTimeout(timeout);
    return Result<OccupancyGrid2D>::failure(timeout);
  }
  return result.get();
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

void Engine::recordUnrecoverableTimeout(const Status& status) {
  std::lock_guard<std::mutex> lock(runtime_->mutex);
  runtime_->unrecoverable_timeout = true;
  if (runtime_->timed_out_module.empty()) {
    runtime_->timed_out_module = status.module_instance;
  }
  if (runtime_->metrics.last_error.isOk()) {
    runtime_->metrics.last_error = status;
  }
}

Status Engine::optimizeAndRebuild() {
  if (state_ != EngineState::Active) {
    return invalidState("optimizeAndRebuild");
  }
  waitLoopIdle();
  if (const Status status = drainLoopConstraints(); !status.isOk()) {
    return status;
  }
  auto trajectory = executeBackendOptimize();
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
  auto map = executeMapRebuild(committed_frames_, *trajectory.value);
  if (!map.ok()) {
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->metrics.global_map_health = HealthState::Error;
      runtime_->metrics.last_error = map.status;
    }
    if (map.status.code == ErrorCode::Timeout) {
      state_ = EngineState::Error;
    }
    return map.status;
  }
  if (map.value->revision_id != trajectory.value->revision_id) {
    return Status::error(ErrorCode::InvalidData, plugins_.global_map.name,
                         "rebuild",
                         "map revision does not match trajectory revision");
  }
  auto occupancy = executeMapProjection(*map.value);
  if (!occupancy.ok()) {
    {
      std::lock_guard<std::mutex> lock(runtime_->mutex);
      runtime_->metrics.projection_health = HealthState::Error;
      runtime_->metrics.last_error = occupancy.status;
    }
    if (occupancy.status.code == ErrorCode::Timeout) {
      state_ = EngineState::Error;
    }
    return occupancy.status;
  }
  if (occupancy.value->revision_id != map.value->revision_id) {
    return Status::error(ErrorCode::InvalidData, plugins_.projection.name,
                         "project",
                         "occupancy revision does not match map revision");
  }
  session_state_.map_revision = map.value->revision_id;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->output.trajectory = std::move(*trajectory.value);
    runtime_->output.map = std::move(*map.value);
    runtime_->output.occupancy = std::move(*occupancy.value);
    runtime_->output.committed_frames = committed_frames_;
    runtime_->output.session_state = session_state_;
    runtime_->output.graph_dirty = false;
  }
  return Status::okStatus();
}

Status Engine::deactivate() {
  if (state_ != EngineState::Active) {
    return invalidState("deactivate");
  }

  Status first_error = flush();
  stopLoopWorker();
  stopMapWorker();
  stopBackendWorker();

  std::string timed_out_module;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    if (runtime_->unrecoverable_timeout) {
      timed_out_module = runtime_->timed_out_module;
      if (first_error.isOk()) {
        first_error = runtime_->metrics.last_error;
      }
    }
  }
  first_error = stopPlugins(plugins_, timed_out_module, first_error);
  runtime_->lifecycle_stopped = true;

  state_ = first_error.isOk() ? EngineState::Inactive : EngineState::Error;
  return first_error;
}

Status Engine::resetSession() {
  if (state_ != EngineState::Inactive) {
    return invalidState("resetSession");
  }

  Status first_error = resetSlot(plugins_.loop_detector);
  const auto reset = [&first_error](const auto& instance) {
    const Status status = resetSlot(instance);
    if (first_error.isOk() && !status.isOk()) first_error = status;
  };
  reset(plugins_.registration);
  reset(plugins_.backend);
  reset(plugins_.global_map);
  reset(plugins_.projection);
  if (!first_error.isOk()) return first_error;

  session_state_ = SessionState{};
  reorder_buffer_.reset(config_.max_lateness_ns);
  previous_committed_frame_.reset();
  committed_frames_.clear();
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    runtime_->metrics = EngineMetrics{};
    runtime_->output = EngineOutputSnapshot{};
    runtime_->pending_loop_constraints.clear();
    runtime_->timed_out_calls.clear();
    runtime_->unrecoverable_timeout = false;
    runtime_->timed_out_module.clear();
    runtime_->lifecycle_stopped = false;
    runtime_->loop_outstanding = 0;
  }
  return Status::okStatus();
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
  EngineMetrics result;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    result = runtime_->metrics;
  }
  result.loop_queue_depth = runtime_->loop_queue.size();
  result.backend_queue_depth = runtime_->backend_queue.size();
  result.map_queue_depth = runtime_->map_queue.size();
  return result;
}

EngineOutputSnapshot Engine::outputSnapshot() const {
  EngineOutputSnapshot snapshot;
  {
    std::lock_guard<std::mutex> lock(runtime_->mutex);
    snapshot = runtime_->output;
    snapshot.metrics = runtime_->metrics;
  }
  snapshot.metrics.loop_queue_depth = runtime_->loop_queue.size();
  snapshot.metrics.backend_queue_depth = runtime_->backend_queue.size();
  snapshot.metrics.map_queue_depth = runtime_->map_queue.size();
  return snapshot;
}

}  // namespace zkyd
