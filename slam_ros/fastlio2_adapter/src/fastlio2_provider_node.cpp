#include "zkyd_mola/ros/frame_transforms.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_provider_node.hpp"

#include <builtin_interfaces/msg/time.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <slam_interfaces/msg/provider_info.hpp>
#include <slam_interfaces/srv/get_provider_info.hpp>
#include <slam_interfaces/srv/reset_provider_session.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <limits>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <utility>

namespace zkyd::fastlio2_adapter {
namespace {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

Status providerError(ErrorCode code, std::string operation,
                     std::string message) {
  return Status::error(code, "fastlio2_provider", std::move(operation),
                       std::move(message));
}

bool forbiddenFrameName(const std::string& name) {
  return name == "camera_init" || name == "body";
}

Status canonicalFrame(const std::string& name, const char* role) {
  if (name.empty()) {
    return providerError(ErrorCode::InvalidConfig, "configure",
                         std::string{role} + " must not be empty");
  }
  if (forbiddenFrameName(name)) {
    return providerError(ErrorCode::InvalidConfig, "configure",
                         std::string{"vendor frame alias is forbidden: "} +
                             name);
  }
  return Status::okStatus();
}

TimestampNs steadyNowNs() {
  return std::chrono::steady_clock::now().time_since_epoch().count();
}

builtin_interfaces::msg::Time toRosTime(TimestampNs nanoseconds) {
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(nanoseconds / 1'000'000'000LL);
  result.nanosec = static_cast<std::uint32_t>(nanoseconds % 1'000'000'000LL);
  return result;
}

std::string trim(std::string value) {
  const auto is_space = [](unsigned char character) {
    return std::isspace(character) != 0;
  };
  value.erase(value.begin(),
              std::find_if_not(value.begin(), value.end(), is_space));
  value.erase(std::find_if_not(value.rbegin(), value.rend(), is_space).base(),
              value.end());
  return value;
}

std::uint8_t healthCode(HealthState state) {
  switch (state) {
    case HealthState::Healthy:
      return slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_HEALTHY;
    case HealthState::Degraded:
      return slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_DEGRADED;
    case HealthState::Error:
      return slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_ERROR;
  }
  return slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_ERROR;
}

template <typename T>
void declareUnlessPresent(rclcpp_lifecycle::LifecycleNode& node,
                          const std::string& name, const T& value) {
  if (!node.has_parameter(name)) node.declare_parameter<T>(name, value);
}

}  // namespace

KeyframeOutputQueue::KeyframeOutputQueue(std::size_t capacity)
    : capacity_(capacity) {}

bool KeyframeOutputQueue::push(LocalMapFrame frame,
                               const std::string& session_id,
                               std::uint64_t stream_revision,
                               std::uint64_t& sequence) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (shutdown_) return false;
  sequence = next_sequence_++;
  QueuedKeyframe item{std::move(frame), session_id, stream_revision,
                      sequence};
  bool overflow = false;
  if (frames_.size() >= capacity_) {
    frames_.pop_front();
    ++overflow_;
    overflow = true;
  }
  frames_.push_back(std::move(item));
  cv_.notify_one();
  return !overflow;
}

std::optional<QueuedKeyframe> KeyframeOutputQueue::pop() {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait(lock, [this] { return !frames_.empty() || shutdown_; });
  if (frames_.empty()) return std::nullopt;
  QueuedKeyframe item = std::move(frames_.front());
  frames_.pop_front();
  return item;
}

void KeyframeOutputQueue::shutdown() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shutdown_ = true;
  }
  cv_.notify_all();
}

std::uint64_t KeyframeOutputQueue::overflow_count() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return overflow_;
}

std::uint64_t KeyframeOutputQueue::next_sequence() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return next_sequence_;
}

Result<slam_interfaces::msg::ProviderFrameV1> makeProviderFrameV1(
    const LocalMapFrame& frame, const std::string& provider_id,
    const std::string& provider_instance, const std::string& session_id,
    std::uint64_t stream_revision, std::uint64_t frame_sequence,
    std::uint32_t contract_minor) {
  for (const auto& [name, role] :
       {std::pair{frame.odom_frame, "odom_frame"},
        std::pair{frame.base_frame, "base_frame"},
        std::pair{frame.cloud_frame, "cloud_frame"}}) {
    if (name.empty() || forbiddenFrameName(name)) {
      return Result<slam_interfaces::msg::ProviderFrameV1>::failure(
          providerError(ErrorCode::InvalidData, "makeProviderFrameV1",
                        std::string{"non-canonical frame for "} + role));
    }
  }
  if (frame.odom_frame == frame.base_frame || frame.timestamp_ns <= 0) {
    return Result<slam_interfaces::msg::ProviderFrameV1>::failure(
        providerError(ErrorCode::InvalidData, "makeProviderFrameV1",
                      "frame is not canonical"));
  }
  if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
    return Result<slam_interfaces::msg::ProviderFrameV1>::failure(
        providerError(status.code, "makeProviderFrameV1",
                      std::move(status.message)));
  }

  slam_interfaces::msg::ProviderFrameV1 message;
  message.contract_minor = contract_minor;
  message.provider_id = provider_id;
  message.provider_instance = provider_instance;
  message.session_id = session_id;
  message.stream_revision = stream_revision;
  message.frame_sequence = frame_sequence;
  message.measurement_stamp = toRosTime(frame.timestamp_ns);
  message.odom_frame = frame.odom_frame;
  message.base_frame = frame.base_frame;
  message.odom_pose.pose.position.x = frame.T_odom_base.t.x();
  message.odom_pose.pose.position.y = frame.T_odom_base.t.y();
  message.odom_pose.pose.position.z = frame.T_odom_base.t.z();
  message.odom_pose.pose.orientation.w = frame.T_odom_base.q.w();
  message.odom_pose.pose.orientation.x = frame.T_odom_base.q.x();
  message.odom_pose.pose.orientation.y = frame.T_odom_base.q.y();
  message.odom_pose.pose.orientation.z = frame.T_odom_base.q.z();
  // Reverse of the core->ROS covariance permutation [Rx Ry Rz Tx Ty Tz] ->
  // [Tx Ty Tz Rx Ry Rz]; the permutation is self-inverse.
  static constexpr std::array<std::size_t, 6> permutation{3, 4, 5, 0, 1, 2};
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      message.odom_pose.covariance[permutation[row] * 6 + permutation[column]] =
          frame.odom_covariance(static_cast<Eigen::Index>(row),
                                static_cast<Eigen::Index>(column));
    }
  }

  sensor_msgs::msg::PointCloud2& cloud = message.local_cloud;
  cloud.header.frame_id = frame.cloud_frame;
  cloud.header.stamp = message.measurement_stamp;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(frame.local_cloud.points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
  for (const PointXYZI& point : frame.local_cloud.points) {
    *x = point.x;
    *y = point.y;
    *z = point.z;
    *intensity = point.intensity;
    ++x;
    ++y;
    ++z;
    ++intensity;
  }
  message.quality = static_cast<float>(frame.quality);
  return Result<slam_interfaces::msg::ProviderFrameV1>::success(
      std::move(message));
}

std::string generateUuidV4() {
  static std::mutex uuid_mutex;
  static std::mt19937_64 generator(std::random_device{}());
  static std::uniform_int_distribution<std::uint64_t> distribution;
  std::lock_guard<std::mutex> lock(uuid_mutex);
  const std::uint64_t first = distribution(generator);
  const std::uint64_t second = distribution(generator);
  const auto byte = [](std::uint64_t word, std::size_t index) {
    return static_cast<unsigned char>((word >> (index * 8)) & 0xFFU);
  };
  unsigned char raw[16];
  for (std::size_t index = 0; index < 8; ++index) {
    raw[index] = byte(first, index);
    raw[index + 8] = byte(second, index);
  }
  raw[6] = (raw[6] & 0x0FU) | 0x40U;  // version 4
  raw[8] = (raw[8] & 0x3FU) | 0x80U;  // RFC 4122 variant
  constexpr char hex[] = "0123456789abcdef";
  std::string uuid;
  uuid.reserve(36);
  for (std::size_t index = 0; index < 16; ++index) {
    if (index == 4 || index == 6 || index == 8 || index == 10) {
      uuid.push_back('-');
    }
    uuid.push_back(hex[raw[index] >> 4]);
    uuid.push_back(hex[raw[index] & 0x0FU]);
  }
  return uuid;
}

struct FastLio2ProviderNode::Impl {
  mutable std::mutex mutex;
  FastLio2ProviderNode& node;

  explicit Impl(FastLio2ProviderNode& owner) : node(owner) {}

  // Identity and session/stream state (guarded by mutex).
  std::string provider_id = "zkyd_mola_fastlio2";
  std::string provider_instance = "fastlio2";
  std::uint32_t version_major = 1;
  std::uint32_t version_minor = 0;
  std::string session_id;
  std::uint64_t stream_revision = 0;

  AdapterConfig pipeline_config;
  FastLio2Pipeline pipeline;

  std::size_t output_queue_capacity = 4;

  // Output publishers are plain rclcpp publishers. Lifecycle gating is
  // enforced explicitly through `output_active`: nothing is published
  // unless the node is active, which keeps the wire silent outside ACTIVE
  // without depending on lifecycle-publisher wrappers.
  rclcpp::Publisher<slam_interfaces::msg::ProviderFrameV1>::SharedPtr frame_pub;
  rclcpp::Publisher<slam_interfaces::msg::ProviderRuntimeStatusV1>::SharedPtr
      status_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub;
  rclcpp::Service<slam_interfaces::srv::GetProviderInfo>::SharedPtr
      provider_info_service;
  rclcpp::Service<slam_interfaces::srv::ResetProviderSession>::SharedPtr
      reset_session_service;
  rclcpp::TimerBase::SharedPtr status_timer;

  std::unique_ptr<KeyframeOutputQueue> queue;
  std::thread worker;

  bool configured = false;
  std::atomic<bool> input_delivery{false};
  std::atomic<bool> output_active{false};

  ProviderMetrics metrics;
  ModuleHealth module_health;
  bool queue_overflow = false;
  std::uint64_t queue_overflow_drops = 0;
  bool have_last_pose = false;
  bool have_last_frame = false;
  builtin_interfaces::msg::Time last_pose_stamp;
  builtin_interfaces::msg::Time last_frame_stamp;

  ModuleHealth healthLocked() {
    ModuleHealth result;
    result.updated_at_ns = steadyNowNs();
    const std::uint8_t state_id = node.get_current_state().id();
    if (state_id == lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED) {
      result.state = HealthState::Error;
      result.message = "fastlio2 provider is finalized";
      return result;
    }
    if (state_id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      result.state = HealthState::Degraded;
      result.message = state_id ==
                               lifecycle_msgs::msg::State::
                                   PRIMARY_STATE_UNCONFIGURED
                           ? "fastlio2 provider is unconfigured"
                           : "fastlio2 provider is configured but inactive";
      return result;
    }
    if (queue_overflow) {
      result.state = HealthState::Degraded;
      result.message =
          "output queue overflow dropped " +
          std::to_string(queue_overflow_drops) + " keyframes";
      return result;
    }
    result.state = module_health.state;
    result.last_error = module_health.last_error;
    result.message =
        module_health.message.empty() ? "provider is healthy"
                                      : module_health.message;
    return result;
  }

  void recordFailure(const Status& status) {
    module_health.state = HealthState::Degraded;
    module_health.last_error = status.code;
    module_health.message = status.message;
    module_health.updated_at_ns = steadyNowNs();
  }

  void recordSuccess() {
    if (module_health.state != HealthState::Healthy) {
      module_health = ModuleHealth{};
      module_health.updated_at_ns = steadyNowNs();
    }
  }

  void publishStatus() {
    // Nothing is published outside ACTIVE; the status at the current
    // session/revision is always republished on activate.
    if (!status_pub || !output_active.load(std::memory_order_acquire)) return;
    slam_interfaces::msg::ProviderRuntimeStatusV1 message;
    {
      std::lock_guard<std::mutex> lock(mutex);
      message.header.stamp = node.get_clock()->now();
      message.header.frame_id = pipeline_config.odom_frame;
      message.contract_minor = kProviderContractMinor;
      message.provider_id = provider_id;
      message.provider_instance = provider_instance;
      message.session_id = session_id;
      message.stream_revision = stream_revision;
      message.mode = slam_interfaces::msg::ProviderRuntimeStatusV1::MODE_MAPPING;
      message.lifecycle_state = node.get_current_state().id();
      const ModuleHealth health = healthLocked();
      message.health = healthCode(health.state);
      message.health_message = health.message;
      if (have_last_pose) message.last_pose_stamp = last_pose_stamp;
      if (have_last_frame) message.last_frame_stamp = last_frame_stamp;
      message.accepted_frames = metrics.frames_published;
      message.rejected_frames =
          metrics.invalid_inputs + metrics.conversion_failures;
      message.gap_events = 0;
      message.duplicate_events = pipeline.metrics().duplicate_odometry +
                                 pipeline.metrics().duplicate_cloud;
    }
    status_pub->publish(message);
  }

  void handleOdometry(const nav_msgs::msg::Odometry& input) {
    if (!input_delivery.load(std::memory_order_acquire)) return;
    PipelineUpdate update;
    Status status;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto result = pipeline.addOdometry(input);
      if (result.ok()) {
        update = std::move(*result.value);
      } else {
        status = std::move(result.status);
      }
    }
    if (!status.isOk()) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        ++metrics.invalid_inputs;
        recordFailure(status);
      }
      publishStatus();
      return;
    }
    if (update.canonical_odometry &&
        output_active.load(std::memory_order_acquire)) {
      odometry_pub->publish(*update.canonical_odometry);
      std::lock_guard<std::mutex> lock(mutex);
      ++metrics.odometry_published;
      last_pose_stamp = update.canonical_odometry->header.stamp;
      have_last_pose = true;
      recordSuccess();
    }
    enqueueKeyframes(std::move(update.keyframes));
  }

  void handleCloud(const sensor_msgs::msg::PointCloud2& input) {
    if (!input_delivery.load(std::memory_order_acquire)) return;
    PipelineUpdate update;
    Status status;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto result = pipeline.addCloud(input);
      if (result.ok()) {
        update = std::move(*result.value);
      } else {
        status = std::move(result.status);
      }
    }
    if (!status.isOk()) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        ++metrics.invalid_inputs;
        recordFailure(status);
      }
      publishStatus();
      return;
    }
    enqueueKeyframes(std::move(update.keyframes));
  }

  void enqueueKeyframes(std::vector<LocalMapFrame> keyframes) {
    if (!queue || keyframes.empty()) return;
    bool status_changed = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      for (LocalMapFrame& frame : keyframes) {
        std::uint64_t sequence = 0;
        const bool accepted = queue->push(
            std::move(frame), session_id, stream_revision, sequence);
        if (!accepted) {
          ++metrics.keyframes_dropped_queue_overflow;
          queue_overflow = true;
          queue_overflow_drops = queue->overflow_count();
          recordFailure(providerError(
              ErrorCode::QueueFull, "enqueueKeyframes",
              "output queue overflow dropped the oldest keyframe"));
          status_changed = true;
        } else {
          queue_overflow = false;
          recordSuccess();
        }
      }
    }
    if (status_changed) publishStatus();
  }

  void workerLoop() {
    while (true) {
      auto item = queue->pop();
      if (!item.has_value()) break;
      std::string id;
      std::string instance;
      {
        std::lock_guard<std::mutex> lock(mutex);
        id = provider_id;
        instance = provider_instance;
      }
      auto converted = makeProviderFrameV1(
          item->frame, id, instance, item->session_id, item->stream_revision,
          item->frame_sequence, kProviderContractMinor);
      if (!converted.ok()) {
        {
          std::lock_guard<std::mutex> lock(mutex);
          ++metrics.conversion_failures;
          recordFailure(converted.status);
        }
        publishStatus();
        continue;
      }
      if (!output_active.load(std::memory_order_acquire)) continue;
      frame_pub->publish(*converted.value);
      {
        std::lock_guard<std::mutex> lock(mutex);
        ++metrics.frames_published;
        last_frame_stamp = converted.value->measurement_stamp;
        have_last_frame = true;
        recordSuccess();
      }
    }
  }

  void handleProviderInfo(
      const slam_interfaces::srv::GetProviderInfo::Request::SharedPtr,
      slam_interfaces::srv::GetProviderInfo::Response::SharedPtr response) {
    try {
      std::lock_guard<std::mutex> lock(mutex);
      auto& info = response->info;
      info.contract_major = kProviderContractMajor;
      info.contract_minor = kProviderContractMinor;
      info.provider_id = provider_id;
      info.provider_major = version_major;
      info.provider_minor = version_minor;
      info.mode = slam_interfaces::msg::ProviderInfo::MODE_MAPPING;
      info.lifecycle_state = node.get_current_state().id();
      const ModuleHealth health = healthLocked();
      info.health = healthCode(health.state);
      info.health_message = health.message;
      // Only capabilities the provider data plane actually offers: pose and
      // odometry outputs, health/status reporting, and the V1 frame stream.
      // No map/save/load/localization capabilities are claimed.
      info.capabilities = {
          slam_interfaces::msg::ProviderInfo::CAP_POSE,
          slam_interfaces::msg::ProviderInfo::CAP_ODOMETRY,
          slam_interfaces::msg::ProviderInfo::CAP_HEALTH,
          kCapabilityProviderFrameV1,
      };
      std::sort(info.capabilities.begin(), info.capabilities.end());
      response->success = true;
      response->error_message.clear();
    } catch (const std::exception& exception) {
      response->success = false;
      response->error_message = exception.what();
    } catch (...) {
      response->success = false;
      response->error_message = "unknown exception while querying provider";
    }
  }

  void handleResetSession(
      const slam_interfaces::srv::ResetProviderSession::Request::SharedPtr
          request,
      slam_interfaces::srv::ResetProviderSession::Response::SharedPtr
          response) {
    try {
      if (node.get_current_state().id() !=
          lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        response->success = false;
        response->error_message =
            "session reset is allowed only while configured and inactive";
        return;
      }
      std::string new_session;
      std::uint64_t revision = 0;
      {
        std::lock_guard<std::mutex> lock(mutex);
        const std::string requested = trim(request->requested_session_id);
        new_session = requested.empty() ? generateUuidV4() : requested;
        pipeline.reset();
        session_id = new_session;
        ++stream_revision;
        revision = stream_revision;
        module_health = ModuleHealth{};
        queue_overflow = false;
        queue_overflow_drops = 0;
      }
      publishStatus();
      response->success = true;
      response->session_id = new_session;
      response->stream_revision = revision;
    } catch (const std::exception& exception) {
      response->success = false;
      response->error_message = exception.what();
    } catch (...) {
      response->success = false;
      response->error_message = "unknown exception while resetting session";
    }
  }
};

FastLio2ProviderNode::FastLio2ProviderNode(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("fastlio2_provider", options),
      impl_(std::make_unique<Impl>(*this)) {
  declareUnlessPresent(*this, "provider.id",
                       std::string{"zkyd_mola_fastlio2"});
  declareUnlessPresent(*this, "provider.instance", std::string{"fastlio2"});
  declareUnlessPresent(*this, "provider.version.major", std::int64_t{1});
  declareUnlessPresent(*this, "provider.version.minor", std::int64_t{0});
  declareUnlessPresent(*this, "mode", std::string{"mapping"});
  declareUnlessPresent(*this, "input.odometry_topic",
                       std::string{"/Odometry"});
  declareUnlessPresent(*this, "input.local_cloud_topic",
                       std::string{"/cloud_registered_body"});
  declareUnlessPresent(*this, "input.odom_frame",
                       std::string{"camera_init"});
  declareUnlessPresent(*this, "input.base_frame", std::string{"body"});
  declareUnlessPresent(*this, "input.cloud_frame", std::string{"body"});
  declareUnlessPresent(*this, "input.t_base_body", std::vector<double>{0,0,0,0,0,0,1});
  declareUnlessPresent(*this, "output.odom_frame", std::string{"odom"});
  declareUnlessPresent(*this, "output.base_frame",
                       std::string{"base_link"});
  declareUnlessPresent(*this, "output.cloud_frame",
                       std::string{"lidar_link"});
  declareUnlessPresent(*this, "pipeline.sync_window_ms", std::int64_t{50});
  declareUnlessPresent(*this, "pipeline.message_timeout_ms",
                       std::int64_t{200});
  declareUnlessPresent(*this, "pipeline.queue_capacity", std::int64_t{100});
  declareUnlessPresent(*this, "pipeline.keyframe_distance_m", 1.0);
  declareUnlessPresent(*this, "pipeline.keyframe_rotation_rad", 0.25);
  declareUnlessPresent(*this, "pipeline.keyframe_max_interval_ms",
                       std::int64_t{1000});
  declareUnlessPresent(*this, "output.queue_capacity", std::int64_t{4});

  parameter_callback_ = add_on_set_parameters_callback([this](const auto&) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful =
        get_current_state().id() ==
        lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED;
    if (!result.successful) {
      result.reason =
          "fastlio2 provider parameters are immutable outside UNCONFIGURED; "
          "cleanup before changing configuration";
    }
    return result;
  });
}

FastLio2ProviderNode::~FastLio2ProviderNode() noexcept {
  impl_->input_delivery.store(false);
  impl_->output_active.store(false);
  try {
    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      if (impl_->queue) impl_->queue->shutdown();
    }
    if (impl_->worker.joinable()) impl_->worker.join();
  } catch (...) {
  }
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_configure(
    const rclcpp_lifecycle::State&) {
  if (impl_->configured) {
    RCLCPP_ERROR(get_logger(), "configure failed: provider is already configured");
    return CallbackReturn::FAILURE;
  }
  try {
    const std::string provider_id = get_parameter("provider.id").as_string();
    const std::string provider_instance =
        get_parameter("provider.instance").as_string();
    const std::int64_t version_major =
        get_parameter("provider.version.major").as_int();
    const std::int64_t version_minor =
        get_parameter("provider.version.minor").as_int();
    const std::string mode = get_parameter("mode").as_string();
    const std::string input_odometry_topic =
        get_parameter("input.odometry_topic").as_string();
    const std::string input_cloud_topic =
        get_parameter("input.local_cloud_topic").as_string();
    const std::string input_odom_frame =
        get_parameter("input.odom_frame").as_string();
    const std::string input_base_frame =
        get_parameter("input.base_frame").as_string();
    const std::string input_cloud_frame =
        get_parameter("input.cloud_frame").as_string();
    const std::string output_odom_frame =
        get_parameter("output.odom_frame").as_string();
    const std::string output_base_frame =
        get_parameter("output.base_frame").as_string();
    const std::string output_cloud_frame =
        get_parameter("output.cloud_frame").as_string();
    const std::int64_t sync_window_ms =
        get_parameter("pipeline.sync_window_ms").as_int();
    const std::int64_t message_timeout_ms =
        get_parameter("pipeline.message_timeout_ms").as_int();
    const std::int64_t pipeline_queue_capacity =
        get_parameter("pipeline.queue_capacity").as_int();
    const double keyframe_distance_m =
        get_parameter("pipeline.keyframe_distance_m").as_double();
    const double keyframe_rotation_rad =
        get_parameter("pipeline.keyframe_rotation_rad").as_double();
    const std::int64_t keyframe_max_interval_ms =
        get_parameter("pipeline.keyframe_max_interval_ms").as_int();
    const std::int64_t output_queue_capacity =
        get_parameter("output.queue_capacity").as_int();

    const auto fail = [this](const Status& status) {
      RCLCPP_ERROR(get_logger(), "configure failed: %s",
                   status.message.c_str());
      return CallbackReturn::FAILURE;
    };

    if (provider_id.empty() || provider_instance.empty()) {
      return fail(providerError(ErrorCode::InvalidConfig, "configure",
                                "provider id and instance must not be empty"));
    }
    if (version_major < 0 || version_minor < 0) {
      return fail(providerError(ErrorCode::InvalidConfig, "configure",
                                "provider version must be non-negative"));
    }
    if (mode != "mapping") {
      return fail(providerError(
          ErrorCode::InvalidConfig, "configure",
          "fastlio2 provider supports mapping mode only"));
    }
    if (input_odometry_topic.empty() || input_cloud_topic.empty()) {
      return fail(providerError(ErrorCode::InvalidConfig, "configure",
                                "input topics must not be empty"));
    }
    if (input_odom_frame.empty() || input_base_frame.empty() ||
        input_cloud_frame.empty() ||
        input_odom_frame == input_base_frame) {
      return fail(providerError(
          ErrorCode::InvalidConfig, "configure",
          "input frames must be non-empty and odom/base must differ"));
    }
    for (const auto& [name, role] :
         {std::pair{output_odom_frame, "output.odom_frame"},
          std::pair{output_base_frame, "output.base_frame"},
          std::pair{output_cloud_frame, "output.cloud_frame"}}) {
      if (const Status status = canonicalFrame(name, role); !status.isOk()) {
        return fail(status);
      }
    }
    if (output_odom_frame == output_base_frame) {
      return fail(providerError(ErrorCode::InvalidConfig, "configure",
                                "output odom/base frames must be distinct"));
    }
    if (sync_window_ms < 0 || message_timeout_ms < 1 ||
        message_timeout_ms < sync_window_ms || pipeline_queue_capacity < 1) {
      return fail(providerError(
          ErrorCode::InvalidConfig, "configure",
          "pipeline sync/timeout/queue configuration is invalid"));
    }
    if (!std::isfinite(keyframe_distance_m) || keyframe_distance_m <= 0.0 ||
        !std::isfinite(keyframe_rotation_rad) ||
        keyframe_rotation_rad <= 0.0 ||
        keyframe_rotation_rad > 3.14159265358979323846 ||
        keyframe_max_interval_ms < 1) {
      return fail(providerError(
          ErrorCode::InvalidConfig, "configure",
          "pipeline keyframe configuration is invalid"));
    }
    if (output_queue_capacity < 2 || output_queue_capacity > 4) {
      return fail(providerError(
          ErrorCode::InvalidConfig, "configure",
          "output.queue_capacity must be within [2, 4]"));
    }

    const auto body_extrinsic = parseRigidTransform(
        get_parameter("input.t_base_body").as_double_array(), "input.t_base_body");
    if (!body_extrinsic.ok()) return fail(body_extrinsic.status);
    AdapterConfig adapter;
    adapter.T_base_body = *body_extrinsic.value;
    adapter.odometry_topic = input_odometry_topic;
    adapter.local_cloud_topic = input_cloud_topic;
    adapter.input_odom_frame = input_odom_frame;
    adapter.input_base_frame = input_base_frame;
    adapter.input_cloud_frame = input_cloud_frame;
    adapter.odom_frame = output_odom_frame;
    adapter.base_frame = output_base_frame;
    adapter.cloud_frame = output_cloud_frame;
    adapter.sync_window_ns = sync_window_ms * 1'000'000LL;
    adapter.message_timeout_ns = message_timeout_ms * 1'000'000LL;
    adapter.queue_capacity =
        static_cast<std::size_t>(pipeline_queue_capacity);
    adapter.keyframe_distance_m = keyframe_distance_m;
    adapter.keyframe_rotation_rad = keyframe_rotation_rad;
    adapter.keyframe_max_interval_ns =
        keyframe_max_interval_ms * 1'000'000LL;

    {
      std::lock_guard<std::mutex> lock(impl_->mutex);
      if (const Status status = impl_->pipeline.configure(adapter);
          !status.isOk()) {
        return fail(status);
      }
      impl_->pipeline_config = std::move(adapter);
      impl_->provider_id = provider_id;
      impl_->provider_instance = provider_instance;
      impl_->version_major = static_cast<std::uint32_t>(version_major);
      impl_->version_minor = static_cast<std::uint32_t>(version_minor);
      impl_->output_queue_capacity =
          static_cast<std::size_t>(output_queue_capacity);
      impl_->session_id = generateUuidV4();
      impl_->stream_revision = 1;
      impl_->metrics = ProviderMetrics{};
      impl_->module_health = ModuleHealth{};
      impl_->queue_overflow = false;
      impl_->queue_overflow_drops = 0;
      impl_->have_last_pose = false;
      impl_->have_last_frame = false;
      impl_->configured = true;
    }

    impl_->frame_pub =
        rclcpp::create_publisher<slam_interfaces::msg::ProviderFrameV1>(
            *this, "frame_v1", frameQos());
    impl_->status_pub =
        rclcpp::create_publisher<
            slam_interfaces::msg::ProviderRuntimeStatusV1>(
            *this, "runtime_status_v1", statusQos());
    impl_->odometry_pub = rclcpp::create_publisher<nav_msgs::msg::Odometry>(
        *this, "odometry", odometryQos());
    impl_->odometry_sub =
        create_subscription<nav_msgs::msg::Odometry>(
            input_odometry_topic, FastLio2Adapter::odometryQos(),
            [this](const nav_msgs::msg::Odometry& message) {
              impl_->handleOdometry(message);
            });
    impl_->cloud_sub = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_cloud_topic, FastLio2Adapter::cloudQos(),
        [this](const sensor_msgs::msg::PointCloud2& message) {
          impl_->handleCloud(message);
        });
    impl_->provider_info_service =
        create_service<slam_interfaces::srv::GetProviderInfo>(
            "provider_info",
            [this](slam_interfaces::srv::GetProviderInfo::Request::SharedPtr
                       request,
                   slam_interfaces::srv::GetProviderInfo::Response::SharedPtr
                       response) {
              impl_->handleProviderInfo(std::move(request),
                                        std::move(response));
            });
    impl_->reset_session_service =
        create_service<slam_interfaces::srv::ResetProviderSession>(
            "reset_session",
            [this](slam_interfaces::srv::ResetProviderSession::Request::
                       SharedPtr request,
                   slam_interfaces::srv::ResetProviderSession::Response::
                       SharedPtr response) {
              impl_->handleResetSession(std::move(request),
                                        std::move(response));
            });
    impl_->status_timer = create_wall_timer(
        std::chrono::seconds(1), [this]() { impl_->publishStatus(); });
    impl_->status_timer->cancel();

    RCLCPP_INFO(get_logger(),
                "configured fastlio2 provider id='%s' instance='%s' "
                "session='%s' revision=%llu",
                impl_->provider_id.c_str(), impl_->provider_instance.c_str(),
                impl_->session_id.c_str(),
                static_cast<unsigned long long>(impl_->stream_revision));
  } catch (const std::exception& exception) {
    RCLCPP_ERROR(get_logger(), "configure failed: %s", exception.what());
    impl_->frame_pub.reset();
    impl_->status_pub.reset();
    impl_->odometry_pub.reset();
    impl_->odometry_sub.reset();
    impl_->cloud_sub.reset();
    impl_->provider_info_service.reset();
    impl_->reset_session_service.reset();
    impl_->status_timer.reset();
    return CallbackReturn::FAILURE;
  }
  return CallbackReturn::SUCCESS;
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_activate(
    const rclcpp_lifecycle::State&) {
  if (!impl_->configured) return CallbackReturn::FAILURE;
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->pipeline.reset();
    impl_->module_health = ModuleHealth{};
    impl_->queue_overflow = false;
    impl_->queue_overflow_drops = 0;
    impl_->queue = std::make_unique<KeyframeOutputQueue>(
        impl_->output_queue_capacity);
  }
  impl_->input_delivery.store(true, std::memory_order_release);
  impl_->output_active.store(true, std::memory_order_release);
  impl_->worker = std::thread([this]() { impl_->workerLoop(); });
  impl_->status_timer->reset();
  impl_->publishStatus();
  RCLCPP_INFO(get_logger(), "fastlio2 provider activated");
  return CallbackReturn::SUCCESS;
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_deactivate(
    const rclcpp_lifecycle::State&) {
  // Stop input delivery first, then flush the queue, publish one final
  // inactive status, then silence all output publishers.
  impl_->input_delivery.store(false, std::memory_order_release);
  impl_->status_timer->cancel();
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->queue) impl_->queue->shutdown();
  }
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->publishStatus();
  impl_->output_active.store(false, std::memory_order_release);
  RCLCPP_INFO(get_logger(), "fastlio2 provider input stopped");
  return CallbackReturn::SUCCESS;
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_cleanup(
    const rclcpp_lifecycle::State&) {
  impl_->input_delivery.store(false, std::memory_order_release);
  impl_->output_active.store(false, std::memory_order_release);
  impl_->status_timer->cancel();
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->queue) impl_->queue->shutdown();
  }
  if (impl_->worker.joinable()) impl_->worker.join();
  impl_->frame_pub.reset();
  impl_->status_pub.reset();
  impl_->odometry_pub.reset();
  impl_->odometry_sub.reset();
  impl_->cloud_sub.reset();
  impl_->provider_info_service.reset();
  impl_->reset_session_service.reset();
  impl_->status_timer.reset();
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->configured = false;
    impl_->session_id.clear();
    impl_->stream_revision = 0;
    impl_->metrics = ProviderMetrics{};
    impl_->module_health = ModuleHealth{};
    impl_->queue_overflow = false;
    impl_->queue_overflow_drops = 0;
    impl_->have_last_pose = false;
    impl_->have_last_frame = false;
  }
  RCLCPP_INFO(get_logger(), "fastlio2 provider cleaned up");
  return CallbackReturn::SUCCESS;
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_shutdown(
    const rclcpp_lifecycle::State&) {
  static_cast<void>(on_cleanup(rclcpp_lifecycle::State{}));
  return CallbackReturn::SUCCESS;
}

FastLio2ProviderNode::CallbackReturn FastLio2ProviderNode::on_error(
    const rclcpp_lifecycle::State&) {
  static_cast<void>(on_cleanup(rclcpp_lifecycle::State{}));
  return CallbackReturn::SUCCESS;
}

ProviderMetrics FastLio2ProviderNode::metrics() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->metrics;
}

ModuleHealth FastLio2ProviderNode::health() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->healthLocked();
}

rclcpp::QoS FastLio2ProviderNode::frameQos() {
  return rclcpp::QoS{rclcpp::KeepLast{4}}.reliable().durability_volatile();
}

rclcpp::QoS FastLio2ProviderNode::statusQos() {
  return rclcpp::QoS{rclcpp::KeepLast{1}}.reliable().transient_local();
}

rclcpp::QoS FastLio2ProviderNode::odometryQos() {
  return rclcpp::QoS{rclcpp::KeepLast{5}}.best_effort().durability_volatile();
}

}  // namespace zkyd::fastlio2_adapter
