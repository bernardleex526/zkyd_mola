#include "zkyd_mola/fastlio2_adapter/fastlio2_adapter.hpp"

#include <tf2_ros/transform_broadcaster.h>
#include "zkyd_mola/ros/frame_transforms.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <limits>
#include <map>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <set>
#include <string>
#include <utility>

namespace zkyd::fastlio2_adapter {
namespace {

constexpr double kPi = 3.14159265358979323846;

Status adapterError(ErrorCode code, std::string operation,
                    std::string message) {
  return Status::error(code, "fastlio2_adapter", std::move(operation),
                       std::move(message));
}

Eigen::Matrix3d skew(const Eigen::Vector3d& value) {
  Eigen::Matrix3d result;
  result << 0, -value.z(), value.y(), value.z(), 0, -value.x(),
            -value.y(), value.x(), 0;
  return result;
}

void transformCovariance(const std::array<double, 36>& input,
                         const Matrix6d& jacobian,
                         std::array<double, 36>& output) {
  using RosMatrix = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  const Matrix6d converted = jacobian * Eigen::Map<const RosMatrix>(input.data()) * jacobian.transpose();
  for (std::size_t row=0; row<6; ++row)
    for (std::size_t col=0; col<6; ++col) output[row*6+col] = converted(row,col);
}

nav_msgs::msg::Odometry canonicalOdometry(const nav_msgs::msg::Odometry& input,
                                         const Pose3D& input_pose,
                                         const AdapterConfig& config) {
  auto output = input;
  output.header.frame_id = config.odom_frame;
  output.child_frame_id = config.base_frame;
  const auto base_in_body = config.T_base_body.toIsometry().inverse();
  const auto pose = Pose3D::fromIsometry(input_pose.toIsometry() * base_in_body);
  output.pose.pose.position.x = pose.t.x();
  output.pose.pose.position.y = pose.t.y();
  output.pose.pose.position.z = pose.t.z();
  output.pose.pose.orientation.x = pose.q.x();
  output.pose.pose.orientation.y = pose.q.y();
  output.pose.pose.orientation.z = pose.q.z();
  output.pose.pose.orientation.w = pose.q.w();
  // ROS pose uncertainty uses fixed parent-frame axes. Moving the measured
  // origin introduces position/rotation correlations through the lever arm.
  Matrix6d pose_jacobian = Matrix6d::Identity();
  pose_jacobian.block<3,3>(0,3) = -skew(input_pose.q * base_in_body.translation());
  transformCovariance(input.pose.covariance, pose_jacobian, output.pose.covariance);

  const auto rotation = config.T_base_body.q.toRotationMatrix();
  Matrix6d twist_jacobian = Matrix6d::Zero();
  twist_jacobian.block<3,3>(0,0) = rotation;
  twist_jacobian.block<3,3>(0,3) = skew(config.T_base_body.t) * rotation;
  twist_jacobian.block<3,3>(3,3) = rotation;
  Eigen::Matrix<double,6,1> twist;
  twist << input.twist.twist.linear.x, input.twist.twist.linear.y, input.twist.twist.linear.z,
           input.twist.twist.angular.x, input.twist.twist.angular.y, input.twist.twist.angular.z;
  twist = (twist_jacobian * twist).eval();
  output.twist.twist.linear.x = twist[0]; output.twist.twist.linear.y = twist[1]; output.twist.twist.linear.z = twist[2];
  output.twist.twist.angular.x = twist[3]; output.twist.twist.angular.y = twist[4]; output.twist.twist.angular.z = twist[5];
  transformCovariance(input.twist.covariance, twist_jacobian, output.twist.covariance);
  return output;
}

Result<TimestampNs> timestampFromRos(
    const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U) {
    return Result<TimestampNs>::failure(adapterError(
        ErrorCode::InvalidData, "timestamp", "ROS timestamp is invalid"));
  }
  const TimestampNs seconds = stamp.sec;
  if (seconds > (std::numeric_limits<TimestampNs>::max() - stamp.nanosec) /
                    1'000'000'000LL) {
    return Result<TimestampNs>::failure(adapterError(
        ErrorCode::InvalidData, "timestamp", "ROS timestamp overflows"));
  }
  const TimestampNs result =
      seconds * 1'000'000'000LL + static_cast<TimestampNs>(stamp.nanosec);
  if (result <= 0) {
    return Result<TimestampNs>::failure(adapterError(
        ErrorCode::InvalidData, "timestamp", "timestamp must be non-zero"));
  }
  return Result<TimestampNs>::success(result);
}

Result<Pose3D> poseFromRos(const geometry_msgs::msg::Pose& pose) {
  Pose3D converted;
  converted.t =
      Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  converted.q = Eigen::Quaterniond(pose.orientation.w, pose.orientation.x,
                                   pose.orientation.y, pose.orientation.z);
  if (const Status status = validatePose(converted); !status.isOk()) {
    return Result<Pose3D>::failure(
        adapterError(status.code, "odometryPose", std::move(status.message)));
  }
  return Result<Pose3D>::success(std::move(converted));
}

const sensor_msgs::msg::PointField* findField(
    const sensor_msgs::msg::PointCloud2& message, const char* name) {
  const auto found =
      std::find_if(message.fields.begin(), message.fields.end(),
                   [name](const auto& field) { return field.name == name; });
  return found == message.fields.end() ? nullptr : &*found;
}

Result<PointCloud> pointCloudFromRos(
    const sensor_msgs::msg::PointCloud2& message) {
  const std::size_t count =
      static_cast<std::size_t>(message.width) * message.height;
  if (count == 0U) {
    return Result<PointCloud>::failure(adapterError(
        ErrorCode::InvalidData, "pointCloud", "point cloud is empty"));
  }
  if (message.point_step == 0U ||
      message.row_step != message.point_step * message.width ||
      message.data.size() <
          static_cast<std::size_t>(message.row_step) * message.height) {
    return Result<PointCloud>::failure(
        adapterError(ErrorCode::InvalidData, "pointCloud",
                     "point cloud buffer layout is inconsistent"));
  }
  for (const char* name : {"x", "y", "z"}) {
    const auto* field = findField(message, name);
    if (field == nullptr ||
        field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        field->count != 1U) {
      return Result<PointCloud>::failure(
          adapterError(ErrorCode::InvalidData, "pointCloud",
                       std::string{"missing FLOAT32 field: "} + name));
    }
  }
  const auto* intensity_field = findField(message, "intensity");
  if (intensity_field != nullptr &&
      (intensity_field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
       intensity_field->count != 1U)) {
    return Result<PointCloud>::failure(
        adapterError(ErrorCode::InvalidData, "pointCloud",
                     "intensity field must be FLOAT32 when present"));
  }

  try {
    PointCloud converted;
    converted.points.reserve(count);
    sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
    if (intensity_field != nullptr) {
      sensor_msgs::PointCloud2ConstIterator<float> intensity(message,
                                                             "intensity");
      for (std::size_t index = 0; index < count;
           ++index, ++x, ++y, ++z, ++intensity) {
        converted.points.push_back({*x, *y, *z, *intensity});
      }
    } else {
      for (std::size_t index = 0; index < count; ++index, ++x, ++y, ++z) {
        converted.points.push_back({*x, *y, *z, 0.0F});
      }
    }
    if (const Status status = validatePointCloud(converted); !status.isOk()) {
      return Result<PointCloud>::failure(
          adapterError(status.code, "pointCloud", std::move(status.message)));
    }
    return Result<PointCloud>::success(std::move(converted));
  } catch (const std::exception& exception) {
    return Result<PointCloud>::failure(
        adapterError(ErrorCode::InvalidData, "pointCloud", exception.what()));
  }
}

double rotationDistance(const Pose3D& first, const Pose3D& second) {
  const double dot = std::clamp(std::abs(first.q.dot(second.q)), 0.0, 1.0);
  return 2.0 * std::acos(dot);
}

template <typename Value>
typename std::map<TimestampNs, Value>::iterator closestWithin(
    std::map<TimestampNs, Value>& values, TimestampNs target,
    TimestampNs window) {
  auto best = values.end();
  TimestampNs best_distance = window + 1;
  const auto consider = [&](auto candidate) {
    if (candidate == values.end()) return;
    const TimestampNs distance = candidate->first > target
                                     ? candidate->first - target
                                     : target - candidate->first;
    if (distance <= window && distance < best_distance) {
      best = candidate;
      best_distance = distance;
    }
  };
  const auto lower = values.lower_bound(target);
  consider(lower);
  if (lower != values.begin()) consider(std::prev(lower));
  return best;
}

template <typename Value>
void trimQueue(std::map<TimestampNs, Value>& values, std::size_t capacity,
               std::uint64_t& counter) {
  while (values.size() > capacity) {
    values.erase(values.begin());
    ++counter;
  }
}

template <typename T>
Status readOptional(const ParameterMap& parameters, const char* name,
                    T& destination) {
  const auto found = parameters.find(name);
  if (found == parameters.end()) return Status::okStatus();
  const auto* value = std::get_if<T>(&found->second);
  if (value == nullptr) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        std::string{name} + " has the wrong type");
  }
  destination = *value;
  return Status::okStatus();
}

Status millisecondsToNanoseconds(std::int64_t milliseconds,
                                 TimestampNs& nanoseconds,
                                 const char* parameter_name, bool allow_zero) {
  if (milliseconds < (allow_zero ? 0 : 1) ||
      milliseconds > std::numeric_limits<TimestampNs>::max() / 1'000'000LL) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        std::string{parameter_name} + " is invalid");
  }
  nanoseconds = milliseconds * 1'000'000LL;
  return Status::okStatus();
}

}  // namespace

Result<Matrix6d> convertRosCovariance(
    const std::array<double, 36>& covariance) {
  // ROS Pose covariance: [Tx, Ty, Tz, Rx, Ry, Rz]. The core contract uses
  // GTSAM Pose3 tangent order: [Rx, Ry, Rz, Tx, Ty, Tz].
  static constexpr std::array<std::size_t, 6> permutation{3, 4, 5, 0, 1, 2};
  Matrix6d converted;
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      converted(static_cast<Eigen::Index>(row),
                static_cast<Eigen::Index>(column)) =
          covariance[permutation[row] * 6 + permutation[column]];
    }
  }
  if (const Status status = validateCovariance(converted); !status.isOk()) {
    return Result<Matrix6d>::failure(adapterError(
        status.code, "odometryCovariance", std::move(status.message)));
  }
  return Result<Matrix6d>::success(std::move(converted));
}

struct FastLio2Pipeline::Impl {
  bool configured = false;
  AdapterConfig config;
  AdapterMetrics metrics;
  std::map<TimestampNs, OdometryEstimate> pending_odometry;
  std::map<TimestampNs, PointCloud> pending_clouds;
  std::set<TimestampNs> seen_odometry;
  std::set<TimestampNs> seen_clouds;
  std::optional<TimestampNs> latest_seen;
  std::optional<TimestampNs> latest_tf;
  std::optional<TimestampNs> latest_synchronized;
  std::optional<TimestampNs> last_keyframe_stamp;
  std::optional<Pose3D> last_keyframe_pose;
  KeyframeId next_keyframe_id = 0;

  void expire() {
    if (!latest_seen || *latest_seen <= config.message_timeout_ns) return;
    const TimestampNs cutoff = *latest_seen - config.message_timeout_ns;
    while (!pending_odometry.empty() &&
           pending_odometry.begin()->first < cutoff) {
      pending_odometry.erase(pending_odometry.begin());
      ++metrics.unmatched_odometry_dropped;
    }
    while (!pending_clouds.empty() && pending_clouds.begin()->first < cutoff) {
      pending_clouds.erase(pending_clouds.begin());
      ++metrics.unmatched_cloud_dropped;
    }
  }

  void recordTimestamp(TimestampNs timestamp) {
    if (!latest_seen || timestamp > *latest_seen) latest_seen = timestamp;
  }

  Status emitPair(std::map<TimestampNs, OdometryEstimate>::iterator odometry,
                  std::map<TimestampNs, PointCloud>::iterator cloud,
                  PipelineUpdate& update) {
    const TimestampNs timestamp = odometry->first;
    OdometryEstimate estimate = std::move(odometry->second);
    PointCloud local_cloud = std::move(cloud->second);
    pending_odometry.erase(odometry);
    pending_clouds.erase(cloud);
    ++metrics.synchronized_pairs;

    if (latest_synchronized && timestamp <= *latest_synchronized) {
      ++metrics.late_frame_dropped;
      return Status::okStatus();
    }
    latest_synchronized = timestamp;

    bool keyframe = !last_keyframe_pose.has_value();
    if (!keyframe) {
      const double translation =
          (estimate.T_odom_base.t - last_keyframe_pose->t).norm();
      const double rotation =
          rotationDistance(estimate.T_odom_base, *last_keyframe_pose);
      const TimestampNs elapsed = timestamp - *last_keyframe_stamp;
      keyframe = translation >= config.keyframe_distance_m ||
                 rotation >= config.keyframe_rotation_rad ||
                 elapsed >= config.keyframe_max_interval_ns;
    }
    if (!keyframe) return Status::okStatus();

    LocalMapFrame frame;
    frame.keyframe_id = next_keyframe_id++;
    frame.timestamp_ns = timestamp;
    frame.odom_frame = config.odom_frame;
    frame.base_frame = config.base_frame;
    frame.cloud_frame = config.cloud_frame;
    frame.T_odom_base = estimate.T_odom_base;
    frame.local_cloud = std::move(local_cloud);
    frame.observation_origin = config.observation_origin;
    frame.odom_covariance = estimate.covariance;
    frame.quality = estimate.quality;
    if (const Status status = validateLocalMapFrame(frame); !status.isOk()) {
      return adapterError(status.code, "emitKeyframe",
                          std::move(status.message));
    }
    last_keyframe_pose = frame.T_odom_base;
    last_keyframe_stamp = timestamp;
    ++metrics.keyframes_emitted;
    update.keyframes.push_back(std::move(frame));
    return Status::okStatus();
  }
};

FastLio2Pipeline::FastLio2Pipeline() : impl_(std::make_unique<Impl>()) {}
FastLio2Pipeline::~FastLio2Pipeline() = default;

Status FastLio2Pipeline::configure(const AdapterConfig& config) {
  if (config.observation_origin && !config.observation_origin->allFinite()) {
    return adapterError(ErrorCode::InvalidConfig, "configure", "observation origin is not finite");
  }
  if (config.odometry_topic.empty() || config.local_cloud_topic.empty() ||
      config.input_odom_frame.empty() || config.input_base_frame.empty() ||
      config.input_cloud_frame.empty() || config.odom_frame.empty() ||
      config.base_frame.empty() || config.cloud_frame.empty()) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        "topics and frame names must not be empty");
  }
  if (config.odom_frame == config.base_frame || config.sync_window_ns < 0 ||
      config.message_timeout_ns < config.sync_window_ns ||
      config.queue_capacity == 0U ||
      !std::isfinite(config.keyframe_distance_m) ||
      config.keyframe_distance_m <= 0.0 ||
      !std::isfinite(config.keyframe_rotation_rad) ||
      config.keyframe_rotation_rad <= 0.0 ||
      config.keyframe_rotation_rad > kPi ||
      config.keyframe_max_interval_ns <= 0) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        "synchronization or keyframe configuration is invalid");
  }
  if (const Status status = validatePose(config.T_base_cloud); !status.isOk()) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        "T_base_cloud is invalid: " + status.message);
  }
  if (const auto status = validatePose(config.T_base_body); !status.isOk()) {
    return adapterError(ErrorCode::InvalidConfig, "configure", "T_base_body is invalid: " + status.message);
  }
  impl_->config = config;
  impl_->configured = true;
  reset();
  return Status::okStatus();
}

void FastLio2Pipeline::reset() {
  impl_->metrics = AdapterMetrics{};
  impl_->pending_odometry.clear();
  impl_->pending_clouds.clear();
  impl_->seen_odometry.clear();
  impl_->seen_clouds.clear();
  impl_->latest_seen.reset();
  impl_->latest_tf.reset();
  impl_->latest_synchronized.reset();
  impl_->last_keyframe_stamp.reset();
  impl_->last_keyframe_pose.reset();
  impl_->next_keyframe_id = 0;
}

Result<PipelineUpdate> FastLio2Pipeline::addOdometry(
    const nav_msgs::msg::Odometry& message) {
  if (!impl_->configured) {
    return Result<PipelineUpdate>::failure(adapterError(
        ErrorCode::InvalidState, "addOdometry", "pipeline is not configured"));
  }
  auto timestamp = timestampFromRos(message.header.stamp);
  if (!timestamp.ok() ||
      message.header.frame_id != impl_->config.input_odom_frame ||
      message.child_frame_id != impl_->config.input_base_frame) {
    ++impl_->metrics.invalid_messages;
    return Result<PipelineUpdate>::failure(
        timestamp.ok()
            ? adapterError(ErrorCode::InvalidData, "addOdometry",
                           "odometry frame ids do not match configuration")
            : timestamp.status);
  }
  if (!impl_->seen_odometry.insert(*timestamp.value).second) {
    ++impl_->metrics.duplicate_odometry;
    return Result<PipelineUpdate>::failure(adapterError(
        ErrorCode::InvalidData, "addOdometry", "duplicate odometry timestamp"));
  }
  auto pose = poseFromRos(message.pose.pose);
  auto covariance = convertRosCovariance(message.pose.covariance);
  if (!pose.ok() || !covariance.ok()) {
    ++impl_->metrics.invalid_messages;
    return Result<PipelineUpdate>::failure(pose.ok() ? covariance.status
                                                     : pose.status);
  }

  auto canonical = canonicalOdometry(message, *pose.value, impl_->config);
  pose = poseFromRos(canonical.pose.pose);
  covariance = convertRosCovariance(canonical.pose.covariance);
  const auto& velocity = canonical.twist.twist;
  const bool valid_twist = std::isfinite(velocity.linear.x) && std::isfinite(velocity.linear.y) &&
      std::isfinite(velocity.linear.z) && std::isfinite(velocity.angular.x) &&
      std::isfinite(velocity.angular.y) && std::isfinite(velocity.angular.z) &&
      std::all_of(canonical.twist.covariance.begin(), canonical.twist.covariance.end(),
                  [](double value) { return std::isfinite(value); });
  if (!pose.ok() || !covariance.ok() || !valid_twist) {
    ++impl_->metrics.invalid_messages;
    return Result<PipelineUpdate>::failure(adapterError(
        ErrorCode::InvalidData, "addOdometry", "invalid transformed odometry/covariance"));
  }

  OdometryEstimate estimate;
  estimate.timestamp_ns = *timestamp.value;
  estimate.odom_frame = impl_->config.odom_frame;
  estimate.base_frame = impl_->config.base_frame;
  estimate.T_odom_base = std::move(*pose.value);
  estimate.covariance = std::move(*covariance.value);
  impl_->pending_odometry.emplace(estimate.timestamp_ns, estimate);
  impl_->recordTimestamp(estimate.timestamp_ns);

  PipelineUpdate update;
  if (!impl_->latest_tf || estimate.timestamp_ns > *impl_->latest_tf) {
    update.canonical_odometry = std::move(canonical);
    impl_->latest_tf = estimate.timestamp_ns;
  } else {
    ++impl_->metrics.late_tf_suppressed;
  }

  const auto cloud = closestWithin(impl_->pending_clouds, estimate.timestamp_ns,
                                   impl_->config.sync_window_ns);
  if (cloud != impl_->pending_clouds.end()) {
    const auto odometry = impl_->pending_odometry.find(estimate.timestamp_ns);
    const Status status = impl_->emitPair(odometry, cloud, update);
    if (!status.isOk()) {
      ++impl_->metrics.invalid_messages;
      return Result<PipelineUpdate>::failure(status);
    }
  }
  impl_->expire();
  trimQueue(impl_->pending_odometry, impl_->config.queue_capacity,
            impl_->metrics.unmatched_odometry_dropped);
  trimQueue(impl_->pending_clouds, impl_->config.queue_capacity,
            impl_->metrics.unmatched_cloud_dropped);
  return Result<PipelineUpdate>::success(std::move(update));
}

Result<PipelineUpdate> FastLio2Pipeline::addCloud(
    const sensor_msgs::msg::PointCloud2& message) {
  if (!impl_->configured) {
    return Result<PipelineUpdate>::failure(adapterError(
        ErrorCode::InvalidState, "addCloud", "pipeline is not configured"));
  }
  auto timestamp = timestampFromRos(message.header.stamp);
  if (!timestamp.ok() ||
      message.header.frame_id != impl_->config.input_cloud_frame) {
    ++impl_->metrics.invalid_messages;
    return Result<PipelineUpdate>::failure(
        timestamp.ok()
            ? adapterError(ErrorCode::InvalidData, "addCloud",
                           "cloud frame id does not match configuration")
            : timestamp.status);
  }
  if (!impl_->seen_clouds.insert(*timestamp.value).second) {
    ++impl_->metrics.duplicate_cloud;
    return Result<PipelineUpdate>::failure(adapterError(
        ErrorCode::InvalidData, "addCloud", "duplicate cloud timestamp"));
  }
  auto converted = pointCloudFromRos(message);
  if (!converted.ok()) {
    ++impl_->metrics.invalid_messages;
    return Result<PipelineUpdate>::failure(converted.status);
  }

  impl_->pending_clouds.emplace(*timestamp.value, std::move(*converted.value));
  impl_->recordTimestamp(*timestamp.value);
  PipelineUpdate update;
  const auto odometry = closestWithin(impl_->pending_odometry, *timestamp.value,
                                      impl_->config.sync_window_ns);
  if (odometry != impl_->pending_odometry.end()) {
    const auto cloud = impl_->pending_clouds.find(*timestamp.value);
    const Status status = impl_->emitPair(odometry, cloud, update);
    if (!status.isOk()) {
      ++impl_->metrics.invalid_messages;
      return Result<PipelineUpdate>::failure(status);
    }
  }
  impl_->expire();
  trimQueue(impl_->pending_odometry, impl_->config.queue_capacity,
            impl_->metrics.unmatched_odometry_dropped);
  trimQueue(impl_->pending_clouds, impl_->config.queue_capacity,
            impl_->metrics.unmatched_cloud_dropped);
  return Result<PipelineUpdate>::success(std::move(update));
}

AdapterMetrics FastLio2Pipeline::metrics() const { return impl_->metrics; }

struct FastLio2Adapter::Impl {
  mutable std::mutex mutex;
  rclcpp_lifecycle::LifecycleNode* node = nullptr;
  FrameCallback callback;
  AdapterConfig config;
  FastLio2Pipeline pipeline;
  bool configured = false;
  bool active = false;
  ModuleHealth module_health;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
      odometry_subscription;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      cloud_subscription;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

  void recordFailure(const Status& status) {
    module_health.state = HealthState::Degraded;
    module_health.last_error = status.code;
    module_health.message = status.message;
  }

  void dispatch(PipelineUpdate update) {
    // The legacy adapter derives its odom TF from the canonical odometry
    // message so there is exactly one conversion source.
    if (update.canonical_odometry && tf_broadcaster) {
      const nav_msgs::msg::Odometry& odometry = *update.canonical_odometry;
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = odometry.header.stamp;
      transform.header.frame_id = odometry.header.frame_id;
      transform.child_frame_id = odometry.child_frame_id;
      transform.transform.translation.x = odometry.pose.pose.position.x;
      transform.transform.translation.y = odometry.pose.pose.position.y;
      transform.transform.translation.z = odometry.pose.pose.position.z;
      transform.transform.rotation = odometry.pose.pose.orientation;
      tf_broadcaster->sendTransform(transform);
    }
    if (!callback) return;
    for (auto& frame : update.keyframes) callback(std::move(frame));
  }

  void handleOdometry(const nav_msgs::msg::Odometry& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active) return;
    auto result = pipeline.addOdometry(message);
    if (!result.ok()) {
      recordFailure(result.status);
      return;
    }
    dispatch(std::move(*result.value));
  }

  void handleCloud(const sensor_msgs::msg::PointCloud2& message) {
    std::lock_guard<std::mutex> lock(mutex);
    if (!active) return;
    auto result = pipeline.addCloud(message);
    if (!result.ok()) {
      recordFailure(result.status);
      return;
    }
    dispatch(std::move(*result.value));
  }
};

FastLio2Adapter::FastLio2Adapter() : impl_(std::make_unique<Impl>()) {}
FastLio2Adapter::~FastLio2Adapter() = default;

std::uint32_t FastLio2Adapter::apiVersion() const { return kPluginApiVersion; }

Status FastLio2Adapter::attachNode(rclcpp_lifecycle::LifecycleNode& node) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active || (impl_->node != nullptr && impl_->node != &node)) {
    return adapterError(ErrorCode::InvalidState, "attachNode",
                        "adapter is active or attached to another node");
  }
  impl_->node = &node;
  return Status::okStatus();
}

Status FastLio2Adapter::detachNode() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return adapterError(ErrorCode::InvalidState, "detachNode",
                        "cannot detach an active adapter");
  }
  impl_->odometry_subscription.reset();
  impl_->cloud_subscription.reset();
  impl_->tf_broadcaster.reset();
  impl_->node = nullptr;
  return Status::okStatus();
}

Status FastLio2Adapter::setFrameCallback(FrameCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return adapterError(ErrorCode::InvalidState, "setFrameCallback",
                        "cannot replace the callback while active");
  }
  impl_->callback = std::move(callback);
  return Status::okStatus();
}

Pose3D FastLio2Adapter::baseToCloud() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->config.T_base_cloud;
}

Status FastLio2Adapter::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active || impl_->node == nullptr) {
    return adapterError(ErrorCode::InvalidState, "configure",
                        "adapter must be attached and inactive");
  }

  AdapterConfig candidate;
  for (const auto& status :
       {readOptional(parameters, "odometry_topic", candidate.odometry_topic),
        readOptional(parameters, "local_cloud_topic",
                     candidate.local_cloud_topic),
        readOptional(parameters, "input_odom_frame",
                     candidate.input_odom_frame),
        readOptional(parameters, "input_base_frame",
                     candidate.input_base_frame),
        readOptional(parameters, "input_cloud_frame",
                     candidate.input_cloud_frame),
        readOptional(parameters, "odom_frame", candidate.odom_frame),
        readOptional(parameters, "base_frame", candidate.base_frame),
        readOptional(parameters, "cloud_frame", candidate.cloud_frame),
        readOptional(parameters, "keyframe_distance_m",
                     candidate.keyframe_distance_m),
        readOptional(parameters, "keyframe_rotation_rad",
                     candidate.keyframe_rotation_rad)}) {
    if (!status.isOk()) return status;
  }

  std::int64_t sync_window_ms = candidate.sync_window_ns / 1'000'000;
  std::int64_t message_timeout_ms = candidate.message_timeout_ns / 1'000'000;
  std::int64_t queue_capacity =
      static_cast<std::int64_t>(candidate.queue_capacity);
  std::vector<double> origin_values;
  const auto origin_status = readOptional(parameters, "observation_origin_in_cloud", origin_values);
  if (!origin_status.isOk()) return origin_status;
  const auto origin = parseObservationOrigin(origin_values);
  if (!origin.ok()) return origin.status;
  candidate.observation_origin = *origin.value;
  std::int64_t keyframe_interval_ms =
      candidate.keyframe_max_interval_ns / 1'000'000;
  for (const auto& status :
       {readOptional(parameters, "sync_window_ms", sync_window_ms),
        readOptional(parameters, "message_timeout_ms", message_timeout_ms),
        readOptional(parameters, "queue_capacity", queue_capacity),
        readOptional(parameters, "keyframe_max_interval_ms",
                     keyframe_interval_ms)}) {
    if (!status.isOk()) return status;
  }
  if (queue_capacity <= 0) {
    return adapterError(ErrorCode::InvalidConfig, "configure",
                        "queue_capacity must be positive");
  }
  candidate.queue_capacity = static_cast<std::size_t>(queue_capacity);
  if (Status status = millisecondsToNanoseconds(
          sync_window_ms, candidate.sync_window_ns, "sync_window_ms", true);
      !status.isOk()) {
    return status;
  }
  if (Status status = millisecondsToNanoseconds(message_timeout_ms,
                                                candidate.message_timeout_ns,
                                                "message_timeout_ms", false);
      !status.isOk()) {
    return status;
  }
  if (Status status = millisecondsToNanoseconds(
          keyframe_interval_ms, candidate.keyframe_max_interval_ns,
          "keyframe_max_interval_ms", false);
      !status.isOk()) {
    return status;
  }

  for (auto binding : {std::pair{"t_base_cloud", &candidate.T_base_cloud},
                       std::pair{"t_base_body", &candidate.T_base_body}}) {
    std::vector<double> values{0,0,0,0,0,0,1};
    const auto status = readOptional(parameters, binding.first, values);
    if (!status.isOk()) return status;
    const auto parsed = parseRigidTransform(values, binding.first);
    if (!parsed.ok()) return parsed.status;
    *binding.second = *parsed.value;
  }

  if (Status status = impl_->pipeline.configure(candidate); !status.isOk()) {
    return status;
  }
  impl_->config = std::move(candidate);
  impl_->configured = true;
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status FastLio2Adapter::resetSession() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return adapterError(ErrorCode::InvalidState, "resetSession",
                        "adapter must be configured and inactive");
  }
  impl_->pipeline.reset();
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status FastLio2Adapter::start() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active || impl_->node == nullptr) {
    return adapterError(ErrorCode::InvalidState, "start",
                        "adapter cannot be started in its current state");
  }
  try {
    impl_->tf_broadcaster =
        std::make_unique<tf2_ros::TransformBroadcaster>(*impl_->node);
    impl_->odometry_subscription =
        impl_->node->create_subscription<nav_msgs::msg::Odometry>(
            impl_->config.odometry_topic, odometryQos(),
            [this](const nav_msgs::msg::Odometry& message) {
              impl_->handleOdometry(message);
            });
    impl_->cloud_subscription =
        impl_->node->create_subscription<sensor_msgs::msg::PointCloud2>(
            impl_->config.local_cloud_topic, cloudQos(),
            [this](const sensor_msgs::msg::PointCloud2& message) {
              impl_->handleCloud(message);
            });
    impl_->active = true;
    return Status::okStatus();
  } catch (const std::exception& exception) {
    impl_->odometry_subscription.reset();
    impl_->cloud_subscription.reset();
    impl_->tf_broadcaster.reset();
    return adapterError(ErrorCode::DependencyFailure, "start",
                        exception.what());
  }
}

Status FastLio2Adapter::stop() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return adapterError(ErrorCode::InvalidState, "stop",
                        "adapter is not active");
  }
  impl_->active = false;
  impl_->odometry_subscription.reset();
  impl_->cloud_subscription.reset();
  impl_->tf_broadcaster.reset();
  return Status::okStatus();
}

ModuleHealth FastLio2Adapter::health() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->module_health;
}

AdapterMetrics FastLio2Adapter::metrics() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->pipeline.metrics();
}

rclcpp::QoS FastLio2Adapter::odometryQos() {
  return rclcpp::QoS{rclcpp::KeepLast{20}}.reliable().durability_volatile();
}

rclcpp::QoS FastLio2Adapter::cloudQos() {
  return rclcpp::QoS{rclcpp::KeepLast{20}}.best_effort().durability_volatile();
}

}  // namespace zkyd::fastlio2_adapter

PLUGINLIB_EXPORT_CLASS(zkyd::fastlio2_adapter::FastLio2Adapter,
                       zkyd::LmrSourcePlugin)
