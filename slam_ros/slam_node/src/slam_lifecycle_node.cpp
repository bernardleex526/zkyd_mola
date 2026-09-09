#include "zkyd_mola/slam_node/slam_lifecycle_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <chrono>
#include <cmath>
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

// Provider version components are reported as uint32 in the contract, so
// parameter values must be representable without overflow.
constexpr std::int64_t kMaxProviderVersionComponent =
    static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max());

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
      name.rfind("plugins.", 0) == 0 || name.rfind("provider.", 0) == 0) {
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

bool finitePoseWithCovariance(
    const geometry_msgs::msg::PoseWithCovariance& value) {
  const auto& p = value.pose.position;
  const auto& q = value.pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
      !std::isfinite(q.w)) {
    return false;
  }
  const double norm =
      std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) return false;
  for (double covariance : value.covariance) {
    if (!std::isfinite(covariance)) return false;
  }
  return true;
}

Pose3D poseFromRos(const geometry_msgs::msg::Pose& value) {
  Pose3D result;
  result.t = Eigen::Vector3d(value.position.x, value.position.y,
                             value.position.z);
  result.q = Eigen::Quaterniond(value.orientation.w, value.orientation.x,
                                value.orientation.y, value.orientation.z);
  result.q.normalize();
  return result;
}

geometry_msgs::msg::Transform transformFromPose(const Pose3D& value) {
  geometry_msgs::msg::Transform result;
  result.translation.x = value.t.x();
  result.translation.y = value.t.y();
  result.translation.z = value.t.z();
  result.rotation.w = value.q.w();
  result.rotation.x = value.q.x();
  result.rotation.y = value.q.y();
  result.rotation.z = value.q.z();
  return result;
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

  declareUnlessPresent(*this, "provider.id",
                       std::string{"zkyd_mola_slam_node"});
  declareUnlessPresent(*this, "provider.version.major", std::int64_t{1});
  declareUnlessPresent(*this, "provider.version.minor", std::int64_t{0});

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
  provider_info_service_ = create_service<slam_interfaces::srv::GetProviderInfo>(
      "/slam/provider_info",
      [this](slam_interfaces::srv::GetProviderInfo::Request::SharedPtr request,
             slam_interfaces::srv::GetProviderInfo::Response::SharedPtr
                 response) {
        handleGetProviderInfo(std::move(request), std::move(response));
      });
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
  initial_pose_publisher_ =
      create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/initialpose", rclcpp::QoS(1).reliable().transient_local());
  set_initial_pose_service_ =
      create_service<slam_interfaces::srv::SetInitialPose>(
          "/slam/set_initial_pose",
          [this](
              slam_interfaces::srv::SetInitialPose::Request::SharedPtr request,
              slam_interfaces::srv::SetInitialPose::Response::SharedPtr
                  response) {
            handleSetInitialPose(std::move(request), std::move(response));
          });
  capability_snapshot_ = staticCapabilities();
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

Result<ProviderDescription> SlamLifecycleNode::readProviderDescription()
    const {
  try {
    ProviderDescription description;
    description.id = get_parameter("provider.id").as_string();
    description.version_major =
        get_parameter("provider.version.major").as_int();
    description.version_minor =
        get_parameter("provider.version.minor").as_int();
    if (description.id.empty()) {
      return Result<ProviderDescription>::failure(configurationError(
          "provider.id", "readProviderDescription",
          "provider id must not be empty"));
    }
    if (description.version_major < 0 ||
        description.version_major > kMaxProviderVersionComponent ||
        description.version_minor < 0 ||
        description.version_minor > kMaxProviderVersionComponent) {
      return Result<ProviderDescription>::failure(configurationError(
          "provider.version", "readProviderDescription",
          "provider version components must be within [0, 4294967295]"));
    }
    return Result<ProviderDescription>::success(std::move(description));
  } catch (const std::exception& exception) {
    return Result<ProviderDescription>::failure(configurationError(
        "provider", "readProviderDescription", exception.what()));
  }
}

CapabilitySnapshot SlamLifecycleNode::staticCapabilities() const {
  CapabilityDerivationInput input;
  input.pose_odometry_output = output_publishers_ != nullptr;
  input.save_map_endpoint = save_map_service_ != nullptr;
  input.load_map_endpoint = load_map_service_ != nullptr;
  input.reset_session_endpoint = reset_session_service_ != nullptr;
  input.diagnostics = diagnostics_publisher_ != nullptr;
  return deriveCapabilitySnapshot(input);
}

CapabilitySnapshot SlamLifecycleNode::runtimeCapabilitiesFor(
    const plugin_loader::LoadedPluginSet& plugins,
    bool localization_channel_available) const {
  CapabilityDerivationInput input;
  input.pose_odometry_output = output_publishers_ != nullptr;
  input.save_map_endpoint = save_map_service_ != nullptr;
  input.load_map_endpoint = load_map_service_ != nullptr;
  input.reset_session_endpoint = reset_session_service_ != nullptr;
  input.diagnostics = diagnostics_publisher_ != nullptr;
  input.source = plugins.source().plugin != nullptr;
  input.backend = plugins.plugins().backend.plugin != nullptr;
  input.global_map = plugins.plugins().global_map.plugin != nullptr;
  input.projection = plugins.plugins().projection.plugin != nullptr;
  // Localization is available only when the configured source accepts the
  // versioned localization callback. Load-map and initial-pose readiness are
  // checked again at activation so capability advertisement never bypasses
  // the runtime safety gate.
  input.localization_pose = localization_channel_available;
  return deriveCapabilitySnapshot(input);
}

OperatingMode SlamLifecycleNode::queryMode() {
  if (get_current_state().id() !=
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
    return operating_mode_;
  }
  try {
    const std::string mode = get_parameter("mode").as_string();
    if (mode == "localization") return OperatingMode::Localization;
    if (mode == "validation") return OperatingMode::Validation;
  } catch (const std::exception&) {
  }
  return OperatingMode::Mapping;
}

rcl_interfaces::msg::SetParametersResult
SlamLifecycleNode::validateParameterChange(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto& parameter : parameters) {
    if (parameter.get_name() == "provider.capabilities") {
      result.successful = false;
      result.reason =
          "provider capabilities are derived from the assembled runtime and "
          "cannot be set";
      return result;
    }
  }
  if (get_current_state().id() ==
      lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
    return result;
  }
  for (const auto& parameter : parameters) {
    if (isProtectedParameter(parameter.get_name())) {
      result.successful = false;
      result.reason =
          "SLAM configuration is immutable outside UNCONFIGURED; cleanup, "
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

  auto provider = readProviderDescription();
  if (!provider.ok()) {
    logFailure(provider.status, "configure");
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
    if (localization_callback_attached_) {
      static_cast<void>(invokeSource(source, "setLocalizationCallback",
                                     [](auto& plugin) {
                                       return plugin.setLocalizationCallback({});
                                     }));
      localization_callback_attached_ = false;
    }
    if (odometry_callback_attached_) {
      static_cast<void>(invokeSource(source, "setOdometryCallback",
                                     [](auto& plugin) {
                                       return plugin.setOdometryCallback({});
                                     }));
      odometry_callback_attached_ = false;
    }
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
    // Optional continuous canonical odometry channel (phase 2C). A source
    // that does not support it (e.g. the legacy in-process adapter with its
    // TF fallback) reports unsupported; that is informational, the provider
    // TF fallback path is kept and configuration continues.
    const Status odometry_status =
        invokeSource(source, "setOdometryCallback", [this](auto& plugin) {
          return plugin.setOdometryCallback(
              [this](const nav_msgs::msg::Odometry& odometry) {
                acceptOdometry(odometry);
              });
        });
    if (odometry_status.isOk()) {
      odometry_callback_attached_ = true;
    } else {
      RCLCPP_WARN(get_logger(),
                  "source plugin does not provide continuous canonical "
                  "odometry (%s); odom->base_link TF, if any, must come from "
                  "the provider fallback",
                  odometry_status.message.c_str());
    }
  }
  if (status.isOk()) {
    const Status localization_status =
        invokeSource(source, "setLocalizationCallback", [this](auto& plugin) {
          return plugin.setLocalizationCallback(
              [this](const slam_interfaces::msg::ProviderLocalizationPoseV1&
                         localization) { acceptLocalization(localization); });
        });
    if (localization_status.isOk()) {
      localization_callback_attached_ = true;
    } else if (configuration.value->mode == OperatingMode::Localization) {
      status = localization_status;
    }
  }

  CapabilitySnapshot candidate_capabilities =
      runtimeCapabilitiesFor(candidate_plugins,
                             localization_callback_attached_);
  if (status.isOk()) {
    status = validateCapabilities(configuration.value->mode,
                                  candidate_capabilities.capabilities);
  }
  Pose3D candidate_source_to_base;
  if (status.isOk()) {
    status = invokeSource(source, "configure", [&source](auto& plugin) {
      return plugin.configure(source.parameters);
    });
  }
  if (status.isOk()) {
    status = invokeSource(source, "baseToCloud", [&candidate_source_to_base](auto& plugin) {
      candidate_source_to_base = plugin.baseToCloud();
      return validatePose(candidate_source_to_base);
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

  source_to_base_ = candidate_source_to_base;
  operating_mode_ = configuration.value->mode;
  frame_names_ = std::move(configuration.value->frames);
  capability_snapshot_ = std::move(candidate_capabilities);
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
  if (const Status capability_status = validateCapabilities(
          operating_mode_, capability_snapshot_.capabilities);
      !capability_status.isOk()) {
    logFailure(capability_status, "activate");
    return CallbackReturn::FAILURE;
  }
  if (operating_mode_ == OperatingMode::Localization &&
      (!loaded_map_archive_.has_value() || !initial_pose_set_)) {
    logFailure(Status::error(
                   ErrorCode::InvalidState, "slam_node", "activate",
                   "localization requires a loaded map and an accepted initial pose"),
               "activate");
    return CallbackReturn::FAILURE;
  }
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
      if (localization_callback_attached_) {
        preserveFirstError(
            first_error,
            invokeSource(loaded_plugins_->source(),
                         "setLocalizationCallback", [](auto& plugin) {
                           return plugin.setLocalizationCallback({});
                         }));
        localization_callback_attached_ = false;
      }
      if (odometry_callback_attached_) {
        preserveFirstError(first_error,
                           invokeSource(loaded_plugins_->source(),
                                        "setOdometryCallback", [](auto& plugin) {
                                          return plugin.setOdometryCallback({});
                                        }));
        odometry_callback_attached_ = false;
      }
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
    capability_snapshot_ = staticCapabilities();
    output_timer_.reset();
    plugin_class_ids_ = PluginClassIds{};
    parameter_summary_.clear();
    loaded_map_archive_.reset();
    initial_pose_set_ = false;
    accepted_localization_poses_ = 0;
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
    const Status transformed = transformCloudToBase(frame, source_to_base_);
    if (!transformed.isOk()) {
      logFailure(transformed, "source cloud transform");
      return;
    }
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

void SlamLifecycleNode::handleGetProviderInfo(
    const slam_interfaces::srv::GetProviderInfo::Request::SharedPtr,
    slam_interfaces::srv::GetProviderInfo::Response::SharedPtr response) noexcept {
  try {
    auto description = readProviderDescription();
    if (!description.ok()) {
      response->success = false;
      response->error_message = description.status.message;
      return;
    }
    response->success = true;
    response->error_message.clear();
    auto& info = response->info;
    info.contract_major = kContractMajor;
    info.contract_minor = kContractMinor;
    info.provider_id = description.value->id;
    info.provider_major =
        static_cast<std::uint32_t>(description.value->version_major);
    info.provider_minor =
        static_cast<std::uint32_t>(description.value->version_minor);
    switch (queryMode()) {
      case OperatingMode::Mapping:
        info.mode = slam_interfaces::msg::ProviderInfo::MODE_MAPPING;
        break;
      case OperatingMode::Localization:
        info.mode = slam_interfaces::msg::ProviderInfo::MODE_LOCALIZATION;
        break;
      case OperatingMode::Validation:
        info.mode = slam_interfaces::msg::ProviderInfo::MODE_VALIDATION;
        break;
    }
    info.lifecycle_state = get_current_state().id();
    // Unified runtime health snapshot shared with the diagnostics path:
    // lifecycle state, source/engine plugin health, and TF availability.
    HealthSnapshotInput health_input;
    collectHealthInput(health_input,
                       engine_ ? engine_->outputSnapshot()
                               : EngineOutputSnapshot{});
    const HealthSnapshot health = computeHealthSnapshot(health_input);
    info.health = health.state;
    info.health_message = health.message;
    info.capabilities = capability_snapshot_.capabilities;
  } catch (const std::exception& exception) {
    response->success = false;
    response->error_message = exception.what();
  } catch (...) {
    response->success = false;
    response->error_message = "unknown exception while querying provider info";
  }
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
          initial_pose_set_ = false;
          accepted_localization_poses_ = 0;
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

void SlamLifecycleNode::handleSetInitialPose(
    const slam_interfaces::srv::SetInitialPose::Request::SharedPtr request,
    slam_interfaces::srv::SetInitialPose::Response::SharedPtr response) noexcept {
  Status status = Status::okStatus();
  try {
    if (!engine_ || !loaded_plugins_ ||
        get_current_state().id() !=
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      status = Status::error(
          ErrorCode::InvalidState, "slam_node", "setInitialPose",
          "initial pose is accepted only while configured and inactive");
    } else if (operating_mode_ != OperatingMode::Localization) {
      status = Status::error(ErrorCode::InvalidState, "slam_node",
                             "setInitialPose",
                             "initial pose requires localization mode");
    } else if (!loaded_map_archive_.has_value()) {
      status = Status::error(ErrorCode::InvalidState, "slam_node",
                             "setInitialPose",
                             "load a map before setting the initial pose");
    } else if (request->initial_pose.header.frame_id != frame_names_.map ||
               !finitePoseWithCovariance(request->initial_pose.pose)) {
      status = Status::error(
          ErrorCode::InvalidData, "slam_node", "setInitialPose",
          "initial pose frame, quaternion, or covariance is invalid");
    } else {
      auto initial_pose = request->initial_pose;
      if (rclcpp::Time(initial_pose.header.stamp, RCL_ROS_TIME).nanoseconds() <=
          0) {
        initial_pose.header.stamp = get_clock()->now();
      }
      initial_pose_publisher_->publish(initial_pose);
      initial_pose_set_ = true;
    }
  } catch (const std::exception& exception) {
    status = Status::error(ErrorCode::InternalError, "slam_node",
                           "setInitialPose", exception.what());
  } catch (...) {
    status = Status::error(ErrorCode::InternalError, "slam_node",
                           "setInitialPose", "unknown exception");
  }
  response->success = status.isOk();
  response->message = status.isOk() ? "ok" : status.message;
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
      if (status.isOk()) {
        initial_pose_set_ = false;
        accepted_localization_poses_ = 0;
      }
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

void SlamLifecycleNode::collectHealthInput(
    HealthSnapshotInput& input,
    const EngineOutputSnapshot& snapshot) noexcept {
  input.lifecycle_state = get_current_state().id();
  input.engine_metrics = snapshot.metrics;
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
}

void SlamLifecycleNode::acceptOdometry(
    const nav_msgs::msg::Odometry& odometry) noexcept {
  if (!accepting_frames_.load(std::memory_order_acquire) || !tf_publisher_) {
    return;
  }
  try {
    const Status status = tf_publisher_->publishOdomToBase(odometry);
    if (!status.isOk()) logFailure(status, "publish odometry TF");
  } catch (const std::exception& exception) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "publish odometry TF", exception.what()),
               "publish odometry TF");
  } catch (...) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "publish odometry TF", "unknown exception"),
               "publish odometry TF");
  }
}

void SlamLifecycleNode::acceptLocalization(
    const slam_interfaces::msg::ProviderLocalizationPoseV1& localization)
    noexcept {
  if (!accepting_frames_.load(std::memory_order_acquire) ||
      operating_mode_ != OperatingMode::Localization ||
      !loaded_map_archive_.has_value() || !initial_pose_set_ ||
      !tf_publisher_ || !output_publishers_) {
    return;
  }
  try {
    if (!localization.converged ||
        localization.map_frame != frame_names_.map ||
        localization.odom_frame != frame_names_.odom ||
        localization.base_frame != frame_names_.base ||
        !finitePoseWithCovariance(localization.map_pose) ||
        !finitePoseWithCovariance(localization.odom_pose)) {
      logFailure(Status::error(
                     ErrorCode::InvalidData, "slam_node",
                     "acceptLocalization",
                     "provider localization pose did not pass the canonical contract"),
                 "accept localization");
      return;
    }

    const rclcpp::Time stamp(localization.measurement_stamp, RCL_ROS_TIME);
    if (stamp.nanoseconds() <= 0) return;

    RosOutputBatch batch;
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.frame_id = frame_names_.map;
    pose.header.stamp = localization.measurement_stamp;
    pose.pose = localization.map_pose;
    batch.pose = pose;

    nav_msgs::msg::Odometry localized_odometry;
    localized_odometry.header = pose.header;
    localized_odometry.child_frame_id = frame_names_.base;
    localized_odometry.pose = localization.map_pose;
    batch.odometry = localized_odometry;

    const Pose3D T_map_base = poseFromRos(localization.map_pose.pose);
    const Pose3D T_odom_base = poseFromRos(localization.odom_pose.pose);
    const Pose3D T_map_odom = Pose3D::fromIsometry(
        T_map_base.toIsometry() * T_odom_base.toIsometry().inverse());
    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.frame_id = frame_names_.map;
    map_to_odom.header.stamp = localization.measurement_stamp;
    map_to_odom.child_frame_id = frame_names_.odom;
    map_to_odom.transform = transformFromPose(T_map_odom);

    const Status published = output_publishers_->publish(batch);
    if (!published.isOk()) {
      logFailure(published, "publish localization");
      return;
    }
    const Status tf_status = tf_publisher_->publish(map_to_odom);
    if (!tf_status.isOk()) {
      logFailure(tf_status, "publish localization TF");
      return;
    }
    ++accepted_localization_poses_;
  } catch (const std::exception& exception) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "acceptLocalization", exception.what()),
               "accept localization");
  } catch (...) {
    logFailure(Status::error(ErrorCode::InternalError, "slam_node",
                             "acceptLocalization", "unknown exception"),
               "accept localization");
  }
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
  input.frames = frame_names_;
  input.snapshot = snapshot;
  input.plugin_class_ids = plugin_class_ids_;
  HealthSnapshotInput health_input;
  collectHealthInput(health_input, snapshot);
  input.lifecycle_state = health_input.lifecycle_state;
  input.source_health = health_input.source_health;
  input.tf_available = health_input.tf_available;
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
      // A loaded mapping archive supplies only immutable map artifacts during
      // localization. Live pose, odometry and map->odom come exclusively from
      // the localization provider callback and must never be overwritten by
      // the final mapping pose stored in the archive.
      if (operating_mode_ == OperatingMode::Localization) {
        converted.value->pose.reset();
        converted.value->odometry.reset();
        converted.value->path.reset();
        converted.value->map_to_odom.reset();
      }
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
    const auto& loop_metrics = snapshot.metrics;
    RCLCPP_INFO(
        get_logger(),
        "loop rejection breakdown: candidates=%zu constraints=%zu rejected=%zu "
        "[missing_history=%zu submap=%zu fitness=%zu overlap=%zu "
        "translation=%zu rotation=%zu constraint=%zu other=%zu]",
        loop_metrics.loop_candidates,
        snapshot.session_state.loop_constraints,
        loop_metrics.loop_registration_rejected,
        loop_metrics.loop_rejected_missing_history,
        loop_metrics.loop_rejected_submap, loop_metrics.loop_rejected_fitness,
        loop_metrics.loop_rejected_overlap,
        loop_metrics.loop_rejected_translation,
        loop_metrics.loop_rejected_rotation,
        loop_metrics.loop_rejected_constraint, loop_metrics.loop_rejected_other);
    if (!snapshot.accepted_loop_constraints.empty()) {
      std::string accepted;
      for (const auto& constraint : snapshot.accepted_loop_constraints) {
        if (!accepted.empty()) accepted += ", ";
        accepted += std::to_string(constraint.from) + "->" +
                    std::to_string(constraint.to);
      }
      RCLCPP_INFO(get_logger(), "accepted loop constraints: %s",
                  accepted.c_str());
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
