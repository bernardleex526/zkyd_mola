#include "zkyd_mola/slam_node/slam_lifecycle_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <lifecycle_msgs/msg/state.hpp>
#include <limits>
#include <map>
#include <memory>
#include <rclcpp/exceptions/exceptions.hpp>
#include <string>
#include <utility>
#include <vector>

#include "zkyd_mola/slam_node/parameter_conversion.hpp"

namespace zkyd::slam_node {
namespace {

using SourceInstance = PluginInstance<LmrSourcePlugin>;

rclcpp::NodeOptions normalizedOptions(rclcpp::NodeOptions options) {
  options.automatically_declare_parameters_from_overrides(true);
  return options;
}

Status configurationError(std::string module, std::string operation,
                          std::string message) {
  return Status::error(ErrorCode::InvalidConfig, std::move(module),
                       std::move(operation), std::move(message));
}

template <typename T>
void declareUnlessPresent(rclcpp_lifecycle::LifecycleNode& node,
                          const std::string& name, const T& value) {
  if (!node.has_parameter(name)) node.declare_parameter<T>(name, value);
}

template <typename Operation>
Status invokeSource(const SourceInstance& source, const char* operation_name,
                    Operation&& operation) {
  if (!source.plugin) {
    return Status::error(ErrorCode::PluginNotFound, source.name, operation_name,
                         "source plugin is not loaded");
  }
  try {
    return operation(*source.plugin);
  } catch (const std::exception& exception) {
    return Status::error(ErrorCode::InternalError, source.name, operation_name,
                         exception.what());
  } catch (...) {
    return Status::error(ErrorCode::InternalError, source.name, operation_name,
                         "unknown plugin exception");
  }
}

bool isProtectedParameter(const std::string& name) {
  if (name == "mode" || name.rfind("frames.", 0) == 0 ||
      name.rfind("plugins.", 0) == 0) {
    return true;
  }
  static const std::array<const char*, 10> engine_parameters{
      "max_lateness_ms",
      "loop_queue_capacity",
      "backend_queue_capacity",
      "map_queue_capacity",
      "plugin_deadline_ms",
      "loop_max_fitness",
      "loop_min_overlap",
      "loop_max_translation_deviation_m",
      "loop_max_rotation_deviation_rad",
      "optimization_period_ms"};
  for (const char* parameter : engine_parameters) {
    if (name == parameter) return true;
  }
  return false;
}

void preserveFirstError(Status& first_error, const Status& candidate) {
  if (first_error.isOk() && !candidate.isOk()) first_error = candidate;
}

template <typename Response>
void setServiceResponse(const Status& status, Response& response) {
  response.success = status.isOk();
  response.error_code = static_cast<std::uint16_t>(status.code);
  response.message = status.isOk() ? "ok" : status.message;
}

}  // namespace

SlamLifecycleNode::SlamLifecycleNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("slam_node", normalizedOptions(options)) {
  declareUnlessPresent(*this, "mode", std::string{"mapping"});
  declareUnlessPresent(*this, "frames.map", std::string{"map"});
  declareUnlessPresent(*this, "frames.odom", std::string{"odom"});
  declareUnlessPresent(*this, "frames.base", std::string{"base_link"});
  declareUnlessPresent(*this, "frames.lidar", std::string{"lidar_link"});
  declareUnlessPresent(*this, "frames.imu", std::string{"imu_link"});
  declareUnlessPresent(*this, "max_lateness_ms", std::int64_t{100});
  declareUnlessPresent(*this, "loop_queue_capacity", std::int64_t{32});
  declareUnlessPresent(*this, "backend_queue_capacity", std::int64_t{64});
  declareUnlessPresent(*this, "map_queue_capacity", std::int64_t{4});
  declareUnlessPresent(*this, "plugin_deadline_ms", std::int64_t{1000});
  declareUnlessPresent(*this, "optimization_period_ms", std::int64_t{1000});
  declareUnlessPresent(*this, "loop_max_fitness", 1.0);
  declareUnlessPresent(*this, "loop_min_overlap", 0.1);
  declareUnlessPresent(*this, "loop_max_translation_deviation_m", 3.0);
  declareUnlessPresent(*this, "loop_max_rotation_deviation_rad", 0.75);

  for (const char* role : {"source", "detector", "registration", "backend",
                           "global_map", "projection"}) {
    const std::string prefix = std::string{"plugins."} + role;
    declareUnlessPresent(*this, prefix + ".name", std::string{});
    declareUnlessPresent(*this, prefix + ".type", std::string{});
    declareUnlessPresent(*this, prefix + ".manifest", std::string{});
    declareUnlessPresent(*this, prefix + ".required_capabilities",
                         std::vector<std::string>{});
  }

  parameter_callback_ =
      add_on_set_parameters_callback([this](const auto& parameters) {
        return validateParameterChange(parameters);
      });
  output_publishers_ = std::make_unique<OutputPublishers>(*this);
  tf_publisher_ = std::make_unique<TfPublisher>(*this);
  diagnostics_publisher_ = std::make_unique<DiagnosticsPublisher>(*this);
  save_map_service_ = create_service<slam_interfaces::srv::SaveMap>(
      "/slam/save_map",
      [this](slam_interfaces::srv::SaveMap::Request::SharedPtr request,
             slam_interfaces::srv::SaveMap::Response::SharedPtr response) {
        handleSaveMap(std::move(request), std::move(response));
      });
  load_map_service_ = create_service<slam_interfaces::srv::LoadMap>(
      "/slam/load_map",
      [this](slam_interfaces::srv::LoadMap::Request::SharedPtr request,
             slam_interfaces::srv::LoadMap::Response::SharedPtr response) {
        handleLoadMap(std::move(request), std::move(response));
      });
  reset_session_service_ = create_service<slam_interfaces::srv::ResetSession>(
      "/slam/reset_session",
      [this](slam_interfaces::srv::ResetSession::Request::SharedPtr request,
             slam_interfaces::srv::ResetSession::Response::SharedPtr response) {
        handleResetSession(std::move(request), std::move(response));
      });
}

SlamLifecycleNode::~SlamLifecycleNode() noexcept {
  static_cast<void>(teardownRuntime(true));
}

Result<std::string> SlamLifecycleNode::resolveManifestPath(
    const std::string& value) const {
  if (value.empty()) {
    return Result<std::string>::failure(configurationError(
        "slam_node", "resolveManifest", "plugin manifest is empty"));
  }
  try {
    constexpr char package_prefix[] = "package://";
    if (value.rfind(package_prefix, 0) == 0) {
      const std::string resource = value.substr(sizeof(package_prefix) - 1);
      const auto separator = resource.find('/');
      if (separator == std::string::npos || separator == 0 ||
          separator + 1 >= resource.size()) {
        return Result<std::string>::failure(configurationError(
            value, "resolveManifest", "invalid package URI"));
      }
      const std::string package = resource.substr(0, separator);
      const std::filesystem::path relative = resource.substr(separator + 1);
      const std::filesystem::path share =
          ament_index_cpp::get_package_share_directory(package);
      return Result<std::string>::success(
          (share / relative).lexically_normal().string());
    }

    std::filesystem::path path = value;
    if (path.is_relative()) path = std::filesystem::absolute(path);
    return Result<std::string>::success(path.lexically_normal().string());
  } catch (const std::exception& exception) {
    return Result<std::string>::failure(
        configurationError(value, "resolveManifest", exception.what()));
  }
}

Result<plugin_loader::PluginLoadSpec> SlamLifecycleNode::readPluginSpec(
    const std::string& role) const {
  try {
    const std::string prefix = "plugins." + role;
    plugin_loader::PluginLoadSpec spec;
    spec.instance_name = get_parameter(prefix + ".name").as_string();
    spec.class_id = get_parameter(prefix + ".type").as_string();
    auto manifest =
        resolveManifestPath(get_parameter(prefix + ".manifest").as_string());
    if (!manifest.ok()) {
      return Result<plugin_loader::PluginLoadSpec>::failure(manifest.status);
    }
    spec.manifest_path = std::move(*manifest.value);
    spec.required_capabilities =
        get_parameter(prefix + ".required_capabilities").as_string_array();
    if (spec.instance_name.empty() || spec.class_id.empty()) {
      return Result<plugin_loader::PluginLoadSpec>::failure(configurationError(
          role, "readPluginSpec", "plugin name and type are required"));
    }

    std::map<std::string, rclcpp::Parameter> ros_parameters;
    const std::string parameter_prefix = prefix + ".params";
    const auto listed = list_parameters({parameter_prefix}, 0);
    for (const auto& full_name : listed.names) {
      if (full_name.size() <= parameter_prefix.size() + 1 ||
          full_name.compare(0, parameter_prefix.size(), parameter_prefix) !=
              0 ||
          full_name[parameter_prefix.size()] != '.') {
        continue;
      }
      ros_parameters.emplace(full_name.substr(parameter_prefix.size() + 1),
                             get_parameter(full_name));
    }
    auto converted = toCoreParameters(ros_parameters);
    if (!converted.ok()) {
      return Result<plugin_loader::PluginLoadSpec>::failure(converted.status);
    }
    spec.parameters = std::move(*converted.value);
    return Result<plugin_loader::PluginLoadSpec>::success(std::move(spec));
  } catch (const std::exception& exception) {
    return Result<plugin_loader::PluginLoadSpec>::failure(
        configurationError(role, "readPluginSpec", exception.what()));
  }
}

Result<SlamLifecycleNode::RuntimeConfiguration>
SlamLifecycleNode::readRuntimeConfiguration() const {
  try {
    RuntimeConfiguration result;
    const std::string mode = get_parameter("mode").as_string();
    if (mode == "mapping") {
      result.mode = OperatingMode::Mapping;
    } else if (mode == "localization") {
      result.mode = OperatingMode::Localization;
    } else if (mode == "validation") {
      result.mode = OperatingMode::Validation;
    } else {
      return Result<RuntimeConfiguration>::failure(configurationError(
          "mode", "readConfiguration",
          "mode must be mapping, localization, or validation"));
    }

    result.frames.map = get_parameter("frames.map").as_string();
    result.frames.odom = get_parameter("frames.odom").as_string();
    result.frames.base = get_parameter("frames.base").as_string();
    result.frames.lidar = get_parameter("frames.lidar").as_string();
    result.frames.imu = get_parameter("frames.imu").as_string();
    if (result.frames.map.empty() || result.frames.odom.empty() ||
        result.frames.base.empty() || result.frames.lidar.empty() ||
        result.frames.imu.empty()) {
      return Result<RuntimeConfiguration>::failure(configurationError(
          "frames", "readConfiguration", "frame names must not be empty"));
    }
    if (result.frames.map == result.frames.odom ||
        result.frames.map == result.frames.base ||
        result.frames.odom == result.frames.base) {
      return Result<RuntimeConfiguration>::failure(
          configurationError("frames", "readConfiguration",
                             "map, odom, and base frames must be distinct"));
    }

    const std::int64_t lateness_ms = get_parameter("max_lateness_ms").as_int();
    if (lateness_ms < 0 ||
        lateness_ms > std::numeric_limits<TimestampNs>::max() / 1'000'000) {
      return Result<RuntimeConfiguration>::failure(configurationError(
          "max_lateness_ms", "readConfiguration",
          "lateness must be non-negative and fit nanoseconds"));
    }
    result.engine.max_lateness_ns = lateness_ms * 1'000'000;

    const auto read_capacity = [this](const char* name,
                                      std::size_t& destination) -> Status {
      const std::int64_t value = get_parameter(name).as_int();
      if (value <= 0) {
        return configurationError(name, "readConfiguration",
                                  "queue capacity must be positive");
      }
      destination = static_cast<std::size_t>(value);
      return Status::okStatus();
    };
    for (const auto& [name, destination] :
         std::array<std::pair<const char*, std::size_t*>, 3>{
             {{"loop_queue_capacity", &result.engine.loop_queue_capacity},
              {"backend_queue_capacity", &result.engine.backend_queue_capacity},
              {"map_queue_capacity", &result.engine.map_queue_capacity}}}) {
      const Status status = read_capacity(name, *destination);
      if (!status.isOk()) {
        return Result<RuntimeConfiguration>::failure(status);
      }
    }
    result.engine.plugin_deadline_ms =
        get_parameter("plugin_deadline_ms").as_int();
    result.optimization_period_ms =
        get_parameter("optimization_period_ms").as_int();
    if (result.optimization_period_ms < 100 ||
        result.optimization_period_ms > 60'000) {
      return Result<RuntimeConfiguration>::failure(configurationError(
          "optimization_period_ms", "readConfiguration",
          "optimization period must be in [100, 60000] milliseconds"));
    }
    result.engine.loop_max_fitness =
        get_parameter("loop_max_fitness").as_double();
    result.engine.loop_min_overlap =
        get_parameter("loop_min_overlap").as_double();
    result.engine.loop_max_translation_deviation_m =
        get_parameter("loop_max_translation_deviation_m").as_double();
    result.engine.loop_max_rotation_deviation_rad =
        get_parameter("loop_max_rotation_deviation_rad").as_double();
    if (const Status status = validateEngineConfig(result.engine);
        !status.isOk()) {
      return Result<RuntimeConfiguration>::failure(status);
    }

    auto source = readPluginSpec("source");
    auto detector = readPluginSpec("detector");
    auto registration = readPluginSpec("registration");
    auto backend = readPluginSpec("backend");
    auto global_map = readPluginSpec("global_map");
    auto projection = readPluginSpec("projection");
    const Status* failure = nullptr;
    for (const auto* candidate : {&source, &detector, &registration, &backend,
                                  &global_map, &projection}) {
      if (!candidate->ok()) {
        failure = &candidate->status;
        break;
      }
    }
    if (failure != nullptr) {
      return Result<RuntimeConfiguration>::failure(*failure);
    }
    result.plugins.source = std::move(*source.value);
    result.plugins.loop_detector = std::move(*detector.value);
    result.plugins.registration = std::move(*registration.value);
    result.plugins.backend = std::move(*backend.value);
    result.plugins.global_map = std::move(*global_map.value);
    result.plugins.projection = std::move(*projection.value);
    return Result<RuntimeConfiguration>::success(std::move(result));
  } catch (const std::exception& exception) {
    return Result<RuntimeConfiguration>::failure(
        configurationError("slam_node", "readConfiguration", exception.what()));
  }
}

rcl_interfaces::msg::SetParametersResult
SlamLifecycleNode::validateParameterChange(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  if (get_current_state().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return result;
  }
  for (const auto& parameter : parameters) {
    if (isProtectedParameter(parameter.get_name())) {
      result.successful = false;
      result.reason =
          "SLAM configuration is immutable while active; deactivate, cleanup, "
          "change configuration, then configure/activate again or restart";
      return result;
    }
  }
  return result;
}

void SlamLifecycleNode::logFailure(const Status& status,
                                   const char* transition) const {
  RCLCPP_ERROR(get_logger(),
               "%s failed: code=%d module='%s' operation='%s' message='%s'",
               transition, static_cast<int>(status.code),
               status.module_instance.c_str(), status.operation.c_str(),
               status.message.c_str());
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_configure(
    const rclcpp_lifecycle::State&) {
  if (engine_ || loaded_plugins_) {
    logFailure(
        configurationError("slam_node", "configure", "runtime already exists"),
        "configure");
    return CallbackReturn::FAILURE;
  }

  auto configuration = readRuntimeConfiguration();
  if (!configuration.ok()) {
    logFailure(configuration.status, "configure");
    return CallbackReturn::FAILURE;
  }

  plugin_loader::PluginSetLoader loader;
  auto loaded_result = loader.load(configuration.value->plugins);
  if (!loaded_result.ok()) {
    logFailure(loaded_result.status, "configure");
    return CallbackReturn::FAILURE;
  }
  plugin_loader::LoadedPluginSet candidate_plugins =
      std::move(*loaded_result.value);
  auto candidate_engine = std::make_unique<Engine>();
  const auto& source = candidate_plugins.source();
  bool source_attached = false;
  const auto release_source = [&]() {
    static_cast<void>(
        invokeSource(source, "setFrameCallback",
                     [](auto& plugin) { return plugin.setFrameCallback({}); }));
    if (source_attached) {
      static_cast<void>(invokeSource(source, "detachNode", [](auto& plugin) {
        return plugin.detachNode();
      }));
    }
  };

  Status status = invokeSource(source, "attachNode", [this](auto& plugin) {
    return plugin.attachNode(*this);
  });
  if (status.isOk()) source_attached = true;
  if (status.isOk()) {
    status = invokeSource(source, "setFrameCallback", [this](auto& plugin) {
      return plugin.setFrameCallback(
          [this](LocalMapFrame frame) { acceptFrame(std::move(frame)); });
    });
  }
  if (status.isOk()) {
    status = invokeSource(source, "configure", [&source](auto& plugin) {
      return plugin.configure(source.parameters);
    });
  }
  if (status.isOk()) {
    status = candidate_engine->configure(configuration.value->engine,
                                         candidate_plugins.plugins());
  }
  if (!status.isOk()) {
    release_source();
    logFailure(status, "configure");
    return CallbackReturn::FAILURE;
  }

  operating_mode_ = configuration.value->mode;
  frame_names_ = std::move(configuration.value->frames);
  optimization_period_ =
      std::chrono::milliseconds(configuration.value->optimization_period_ms);
  plugin_class_ids_ = {
      configuration.value->plugins.source.class_id,
      configuration.value->plugins.loop_detector.class_id,
      configuration.value->plugins.registration.class_id,
      configuration.value->plugins.backend.class_id,
      configuration.value->plugins.global_map.class_id,
      configuration.value->plugins.projection.class_id,
  };
  parameter_summary_.clear();
  auto parameter_names = list_parameters({}, 0).names;
  std::sort(parameter_names.begin(), parameter_names.end());
  parameter_summary_.reserve(parameter_names.size());
  for (const std::string& parameter_name : parameter_names) {
    parameter_summary_.emplace_back(
        parameter_name, get_parameter(parameter_name).value_to_string());
  }
  engine_ = std::move(candidate_engine);
  loaded_plugins_.emplace(std::move(candidate_plugins));
  output_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                    [this]() { publishRuntimeOutputs(true); });
  output_timer_->cancel();
  RCLCPP_INFO(get_logger(), "configured transactional SLAM plugin set");
  return CallbackReturn::SUCCESS;
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_activate(
    const rclcpp_lifecycle::State&) {
  if (!engine_ || !loaded_plugins_) return CallbackReturn::FAILURE;
  const auto& source = loaded_plugins_->source();
  Status status = invokeSource(source, "resetSession", [](auto& plugin) {
    return plugin.resetSession();
  });
  if (status.isOk()) status = output_publishers_->activate();
  if (status.isOk()) status = tf_publisher_->activate();
  if (status.isOk()) status = diagnostics_publisher_->activate();
  if (status.isOk()) status = engine_->activate();
  if (status.isOk()) {
    last_optimization_ =
        std::chrono::steady_clock::now() - optimization_period_;
    output_timer_->reset();
    publishRuntimeOutputs(false);
    accepting_frames_.store(true, std::memory_order_release);
    status = invokeSource(source, "start",
                          [](auto& plugin) { return plugin.start(); });
    if (status.isOk()) source_active_ = true;
  }
  if (!status.isOk()) {
    accepting_frames_.store(false, std::memory_order_release);
    if (output_timer_) output_timer_->cancel();
    if (engine_->state() == EngineState::Active) {
      const Status rollback = engine_->deactivate();
      if (!rollback.isOk()) logFailure(rollback, "activate rollback");
    }
    if (diagnostics_publisher_ && diagnostics_publisher_->active()) {
      static_cast<void>(diagnostics_publisher_->deactivate());
    }
    if (tf_publisher_ && tf_publisher_->active()) {
      static_cast<void>(tf_publisher_->deactivate());
    }
    if (output_publishers_ && output_publishers_->active()) {
      static_cast<void>(output_publishers_->deactivate());
    }
    logFailure(status, "activate");
    return CallbackReturn::FAILURE;
  }
  RCLCPP_INFO(get_logger(), "SLAM input activated");
  return CallbackReturn::SUCCESS;
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_deactivate(
    const rclcpp_lifecycle::State&) {
  if (!engine_ || !loaded_plugins_) return CallbackReturn::FAILURE;
  accepting_frames_.store(false, std::memory_order_release);
  if (output_timer_) output_timer_->cancel();
  Status first_error = invokeSource(loaded_plugins_->source(), "stop",
                                    [](auto& plugin) { return plugin.stop(); });
  source_active_ = false;
  preserveFirstError(first_error, engine_->flush());
  const EngineOutputSnapshot before_optimization = engine_->outputSnapshot();
  if (before_optimization.graph_dirty &&
      engine_->state() == EngineState::Active) {
    preserveFirstError(first_error, engine_->optimizeAndRebuild());
  }
  publishRuntimeOutputs(false);
  preserveFirstError(first_error, engine_->deactivate());
  if (diagnostics_publisher_ && diagnostics_publisher_->active()) {
    preserveFirstError(first_error, diagnostics_publisher_->deactivate());
  }
  if (tf_publisher_ && tf_publisher_->active()) {
    preserveFirstError(first_error, tf_publisher_->deactivate());
  }
  if (output_publishers_ && output_publishers_->active()) {
    preserveFirstError(first_error, output_publishers_->deactivate());
  }
  if (!first_error.isOk()) {
    logFailure(first_error, "deactivate");
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "SLAM input stopped and engine flushed");
  return CallbackReturn::SUCCESS;
}

Status SlamLifecycleNode::teardownRuntime(bool stop_active) noexcept {
  accepting_frames_.store(false, std::memory_order_release);
  if (output_timer_) output_timer_->cancel();
  Status first_error = Status::okStatus();
  try {
    if (loaded_plugins_ && source_active_ && stop_active) {
      preserveFirstError(first_error, invokeSource(loaded_plugins_->source(),
                                                   "stop", [](auto& plugin) {
                                                     return plugin.stop();
                                                   }));
      source_active_ = false;
    }
    if (engine_ && engine_->state() == EngineState::Active && stop_active) {
      preserveFirstError(first_error, engine_->deactivate());
    }
    if (diagnostics_publisher_ && diagnostics_publisher_->active()) {
      preserveFirstError(first_error, diagnostics_publisher_->deactivate());
    }
    if (tf_publisher_ && tf_publisher_->active()) {
      preserveFirstError(first_error, tf_publisher_->deactivate());
    }
    if (output_publishers_ && output_publishers_->active()) {
      preserveFirstError(first_error, output_publishers_->deactivate());
    }
    if (loaded_plugins_) {
      preserveFirstError(first_error,
                         invokeSource(loaded_plugins_->source(),
                                      "setFrameCallback", [](auto& plugin) {
                                        return plugin.setFrameCallback({});
                                      }));
      preserveFirstError(
          first_error,
          invokeSource(loaded_plugins_->source(), "detachNode",
                       [](auto& plugin) { return plugin.detachNode(); }));
    }
    if (engine_ && (engine_->state() == EngineState::Created ||
                    engine_->state() == EngineState::Inactive)) {
      preserveFirstError(first_error, engine_->finalize());
    }
    engine_.reset();
    loaded_plugins_.reset();
    output_timer_.reset();
    plugin_class_ids_ = PluginClassIds{};
    parameter_summary_.clear();
    loaded_map_archive_.reset();
  } catch (const std::exception& exception) {
    preserveFirstError(first_error,
                       Status::error(ErrorCode::InternalError, "slam_node",
                                     "teardown", exception.what()));
  } catch (...) {
    preserveFirstError(first_error,
                       Status::error(ErrorCode::InternalError, "slam_node",
                                     "teardown", "unknown exception"));
  }
  return first_error;
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_cleanup(
    const rclcpp_lifecycle::State&) {
  const Status status = teardownRuntime(false);
  if (!status.isOk()) {
    logFailure(status, "cleanup");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_shutdown(
    const rclcpp_lifecycle::State&) {
  const Status status = teardownRuntime(true);
  if (!status.isOk()) logFailure(status, "shutdown");
  return CallbackReturn::SUCCESS;
}

SlamLifecycleNode::CallbackReturn SlamLifecycleNode::on_error(
    const rclcpp_lifecycle::State&) {
  const Status status = teardownRuntime(true);
  if (!status.isOk()) logFailure(status, "error cleanup");
  return CallbackReturn::SUCCESS;
}

void SlamLifecycleNode::acceptFrame(LocalMapFrame frame) noexcept {
  if (!accepting_frames_.load(std::memory_order_acquire) || !engine_) return;
  try {
    const Status status = engine_->feed(frame);
    if (!status.isOk()) logFailure(status, "feed");
  } catch (const std::exception& exception) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node", "feed",
                             exception.what()),
               "feed");
  } catch (...) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node", "feed",
                             "unknown exception"),
               "feed");
  }
}

Result<MapArchive> SlamLifecycleNode::archiveForPersistence() const {
  if (!engine_) {
    return Result<MapArchive>::failure(
        Status::error(ErrorCode::InvalidState, "slam_node", "saveMap",
                      "SLAM must be configured before saving a map"));
  }
  if (operating_mode_ == OperatingMode::Localization &&
      loaded_map_archive_.has_value()) {
    return Result<MapArchive>::success(*loaded_map_archive_);
  }
  const EngineOutputSnapshot snapshot = engine_->outputSnapshot();
  if (snapshot.trajectory.has_value() && snapshot.map.has_value() &&
      snapshot.occupancy.has_value()) {
    MapArchive archive;
    archive.snapshot = snapshot;
    archive.provenance.frames = frame_names_;
    archive.provenance.plugins = plugin_class_ids_;
    archive.provenance.parameter_summary = parameter_summary_;
    return Result<MapArchive>::success(std::move(archive));
  }
  if (loaded_map_archive_.has_value()) {
    return Result<MapArchive>::success(*loaded_map_archive_);
  }
  return Result<MapArchive>::failure(
      Status::error(ErrorCode::InvalidData, "slam_node", "saveMap",
                    "no revision-consistent trajectory and map are available"));
}

EngineOutputSnapshot SlamLifecycleNode::publicationSnapshot() const {
  if (!engine_) return {};
  EngineOutputSnapshot snapshot = engine_->outputSnapshot();
  if (operating_mode_ == OperatingMode::Localization &&
      loaded_map_archive_.has_value()) {
    snapshot = loaded_map_archive_->snapshot;
  }
  return snapshot;
}

void SlamLifecycleNode::handleSaveMap(
    const slam_interfaces::srv::SaveMap::Request::SharedPtr request,
    slam_interfaces::srv::SaveMap::Response::SharedPtr response) noexcept {
  Status status;
  try {
    auto archive = archiveForPersistence();
    status = archive.ok()
                 ? saveMapArchive(request->absolute_path, *archive.value)
                 : archive.status;
  } catch (const std::exception& exception) {
    status = Status::error(ErrorCode::InternalError, "slam_node", "saveMap",
                           exception.what());
  } catch (...) {
    status = Status::error(ErrorCode::InternalError, "slam_node", "saveMap",
                           "unknown exception");
  }
  setServiceResponse(status, *response);
}

void SlamLifecycleNode::handleLoadMap(
    const slam_interfaces::srv::LoadMap::Request::SharedPtr request,
    slam_interfaces::srv::LoadMap::Response::SharedPtr response) noexcept {
  Status status = Status::okStatus();
  try {
    if (!engine_ || !loaded_plugins_ ||
        get_current_state().id() !=
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      status = Status::error(
          ErrorCode::InvalidState, "slam_node", "loadMap",
          "map loading is allowed only while configured and inactive");
    } else if (operating_mode_ != OperatingMode::Localization) {
      status = Status::error(ErrorCode::InvalidState, "slam_node", "loadMap",
                             "map loading requires localization mode");
    } else {
      auto archive = loadMapArchive(request->absolute_path);
      if (!archive.ok()) {
        status = archive.status;
      } else if (archive.value->provenance.frames.map != frame_names_.map ||
                 archive.value->provenance.frames.odom != frame_names_.odom ||
                 archive.value->provenance.frames.base != frame_names_.base) {
        status = Status::error(
            ErrorCode::InvalidData, "slam_node", "loadMap",
            "archive canonical frames do not match the configured frames");
      } else {
        status =
            invokeSource(loaded_plugins_->source(), "resetSession",
                         [](auto& plugin) { return plugin.resetSession(); });
        if (status.isOk()) status = engine_->resetSession();
        if (status.isOk()) {
          loaded_map_archive_ = std::move(*archive.value);
        }
      }
    }
  } catch (const std::exception& exception) {
    status = Status::error(ErrorCode::InternalError, "slam_node", "loadMap",
                           exception.what());
  } catch (...) {
    status = Status::error(ErrorCode::InternalError, "slam_node", "loadMap",
                           "unknown exception");
  }
  setServiceResponse(status, *response);
}

void SlamLifecycleNode::handleResetSession(
    const slam_interfaces::srv::ResetSession::Request::SharedPtr request,
    slam_interfaces::srv::ResetSession::Response::SharedPtr response) noexcept {
  Status status = Status::okStatus();
  try {
    if (!engine_ || !loaded_plugins_ ||
        get_current_state().id() !=
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      status = Status::error(
          ErrorCode::InvalidState, "slam_node", "resetSession",
          "session reset is allowed only while configured and inactive");
    } else {
      status = invokeSource(loaded_plugins_->source(), "resetSession",
                            [](auto& plugin) { return plugin.resetSession(); });
      if (status.isOk()) status = engine_->resetSession();
      if (status.isOk() && !request->preserve_loaded_map) {
        loaded_map_archive_.reset();
      }
    }
  } catch (const std::exception& exception) {
    status = Status::error(ErrorCode::InternalError, "slam_node",
                           "resetSession", exception.what());
  } catch (...) {
    status = Status::error(ErrorCode::InternalError, "slam_node",
                           "resetSession", "unknown exception");
  }
  setServiceResponse(status, *response);
}

DiagnosticsInput SlamLifecycleNode::diagnosticsInput(
    const EngineOutputSnapshot& snapshot, const rclcpp::Time& now) noexcept {
  DiagnosticsInput input;
  switch (operating_mode_) {
    case OperatingMode::Mapping:
      input.mode = slam_interfaces::msg::SystemStatus::MODE_MAPPING;
      break;
    case OperatingMode::Localization:
      input.mode = slam_interfaces::msg::SystemStatus::MODE_LOCALIZATION;
      break;
    case OperatingMode::Validation:
      input.mode = slam_interfaces::msg::SystemStatus::MODE_VALIDATION;
      break;
  }
  input.lifecycle_state = get_current_state().id();
  input.frames = frame_names_;
  input.snapshot = snapshot;
  input.plugin_class_ids = plugin_class_ids_;
  if (loaded_plugins_ && loaded_plugins_->source().plugin) {
    try {
      input.source_health = loaded_plugins_->source().plugin->health();
    } catch (...) {
      input.source_health.state = HealthState::Error;
      input.source_health.last_error = ErrorCode::InternalError;
      input.source_health.message = "source health() threw an exception";
    }
  }
  input.tf_available = tf_publisher_ && tf_publisher_->hasPublished();
  if (input.tf_available) {
    input.tf_age_ms =
        (now - tf_publisher_->lastPublishTime()).nanoseconds() / 1'000'000LL;
  }
  return input;
}

void SlamLifecycleNode::publishRuntimeOutputs(
    bool allow_optimization) noexcept {
  if (!engine_ || !output_publishers_ || !output_publishers_->active() ||
      !tf_publisher_ || !tf_publisher_->active() || !diagnostics_publisher_ ||
      !diagnostics_publisher_->active()) {
    return;
  }
  try {
    EngineOutputSnapshot live_snapshot = engine_->outputSnapshot();
    EngineOutputSnapshot snapshot = publicationSnapshot();
    const auto steady_now = std::chrono::steady_clock::now();
    if (allow_optimization && engine_->state() == EngineState::Active &&
        live_snapshot.graph_dirty &&
        steady_now - last_optimization_ >= optimization_period_) {
      const Status optimized = engine_->optimizeAndRebuild();
      last_optimization_ = steady_now;
      if (!optimized.isOk()) {
        logFailure(optimized, "periodic optimize");
      }
      snapshot = publicationSnapshot();
    }

    const rclcpp::Time now = get_clock()->now();
    if (now.nanoseconds() <= 0) return;
    auto converted = makeRosOutputBatch(snapshot, frame_names_, now);
    if (!converted.ok()) {
      logFailure(converted.status, "publish outputs");
    } else {
      const Status published = output_publishers_->publish(*converted.value);
      if (!published.isOk()) logFailure(published, "publish outputs");
      if (converted.value->map_to_odom.has_value()) {
        const Status tf_status =
            tf_publisher_->publish(*converted.value->map_to_odom);
        if (!tf_status.isOk()) logFailure(tf_status, "publish TF");
      }
    }
    const Status diagnostic_status =
        diagnostics_publisher_->publish(diagnosticsInput(snapshot, now), now);
    if (!diagnostic_status.isOk()) {
      logFailure(diagnostic_status, "publish diagnostics");
    }
  } catch (const std::exception& exception) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "publishRuntimeOutputs", exception.what()),
               "publish outputs");
  } catch (...) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "publishRuntimeOutputs", "unknown exception"),
               "publish outputs");
  }
}

}  // namespace zkyd::slam_node
