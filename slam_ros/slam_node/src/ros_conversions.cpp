#include <limits>
#include "zkyd_mola/slam_node/ros_conversions.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <geometry_msgs/msg/point.hpp>
#include <map>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

namespace zkyd::slam_node {
Status transformCloudToBase(LocalMapFrame& frame, const Pose3D& T_base_cloud) {
  if (frame.base_frame.empty() || frame.cloud_frame.empty()) {
    return Status::error(ErrorCode::InvalidData, "slam_node", "transformCloudToBase", "empty source/base frame");
  }
  if (const auto status = validatePose(T_base_cloud); !status.isOk()) return status;
  if (const auto status = validatePointCloud(frame.local_cloud); !status.isOk()) return status;
  const auto transform = T_base_cloud.toIsometry();
  const double limit = std::numeric_limits<float>::max();
  for (auto& point : frame.local_cloud.points) {
    const Eigen::Vector3d converted = transform * Eigen::Vector3d(point.x, point.y, point.z);
    if (!converted.allFinite() || converted.cwiseAbs().maxCoeff() > limit) {
      return Status::error(ErrorCode::InvalidData, "slam_node", "transformCloudToBase",
                           "transformed cloud exceeds finite float32 coordinates");
    }
    point.x = static_cast<float>(converted.x());
    point.y = static_cast<float>(converted.y());
    point.z = static_cast<float>(converted.z());
  }
  if (frame.observation_origin) {
    const Eigen::Vector3d origin = transform * *frame.observation_origin;
    if (!origin.allFinite()) {
      return Status::error(ErrorCode::InvalidData, "slam_node", "transformCloudToBase",
                           "observation origin is not finite");
    }
    frame.observation_origin = origin;
  }
  frame.cloud_frame = frame.base_frame;
  return Status::okStatus();
}

namespace {

Status conversionError(std::string message) {
  return Status::error(ErrorCode::InvalidData, "slam_outputs", "convert",
                       std::move(message));
}

builtin_interfaces::msg::Time toRosTime(TimestampNs timestamp) {
  builtin_interfaces::msg::Time result;
  result.sec = static_cast<std::int32_t>(timestamp / 1'000'000'000LL);
  result.nanosec = static_cast<std::uint32_t>(timestamp % 1'000'000'000LL);
  return result;
}

geometry_msgs::msg::Pose toRosPose(const Pose3D& pose) {
  geometry_msgs::msg::Pose result;
  result.position.x = pose.t.x();
  result.position.y = pose.t.y();
  result.position.z = pose.t.z();
  result.orientation.w = pose.q.w();
  result.orientation.x = pose.q.x();
  result.orientation.y = pose.q.y();
  result.orientation.z = pose.q.z();
  return result;
}

geometry_msgs::msg::Transform toRosTransform(const Pose3D& pose) {
  geometry_msgs::msg::Transform result;
  result.translation.x = pose.t.x();
  result.translation.y = pose.t.y();
  result.translation.z = pose.t.z();
  result.rotation.w = pose.q.w();
  result.rotation.x = pose.q.x();
  result.rotation.y = pose.q.y();
  result.rotation.z = pose.q.z();
  return result;
}

std::array<double, 36> toRosCovariance(const Matrix6d& covariance) {
  static constexpr std::array<std::size_t, 6> permutation{3, 4, 5, 0, 1, 2};
  std::array<double, 36> result{};
  for (std::size_t row = 0; row < 6; ++row) {
    for (std::size_t column = 0; column < 6; ++column) {
      result[row * 6 + column] =
          covariance(static_cast<Eigen::Index>(permutation[row]),
                     static_cast<Eigen::Index>(permutation[column]));
    }
  }
  return result;
}

sensor_msgs::msg::PointCloud2 toRosPointCloud(
    const MapRevision& map, const builtin_interfaces::msg::Time& stamp) {
  sensor_msgs::msg::PointCloud2 result;
  result.header.frame_id = map.frame_id;
  result.header.stamp = stamp;
  result.height = 1;
  result.is_dense = true;
  sensor_msgs::PointCloud2Modifier modifier(result);
  modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
      sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
      sensor_msgs::msg::PointField::FLOAT32);
  modifier.resize(map.points.points.size());
  sensor_msgs::PointCloud2Iterator<float> x(result, "x");
  sensor_msgs::PointCloud2Iterator<float> y(result, "y");
  sensor_msgs::PointCloud2Iterator<float> z(result, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(result, "intensity");
  for (const PointXYZI& point : map.points.points) {
    *x = point.x;
    *y = point.y;
    *z = point.z;
    *intensity = point.intensity;
    ++x;
    ++y;
    ++z;
    ++intensity;
  }
  return result;
}

nav_msgs::msg::OccupancyGrid toRosOccupancy(
    const OccupancyGrid2D& grid, const builtin_interfaces::msg::Time& stamp) {
  nav_msgs::msg::OccupancyGrid result;
  result.header.frame_id = grid.frame_id;
  result.header.stamp = stamp;
  result.info.map_load_time = stamp;
  result.info.resolution = static_cast<float>(grid.resolution_m);
  result.info.width = grid.width;
  result.info.height = grid.height;
  result.info.origin = toRosPose(grid.origin);
  result.data = grid.cells;
  return result;
}

geometry_msgs::msg::Point pointFromPose(const Pose3D& pose) {
  geometry_msgs::msg::Point result;
  result.x = pose.t.x();
  result.y = pose.t.y();
  result.z = pose.t.z();
  return result;
}

}  // namespace

Result<RosOutputBatch> makeRosOutputBatch(
    const EngineOutputSnapshot& snapshot, const FrameNames& frames,
    const rclcpp::Time& publication_time) {
  if (publication_time.nanoseconds() <= 0) {
    return Result<RosOutputBatch>::failure(
        conversionError("publication time must be non-zero"));
  }
  if (frames.map.empty() || frames.odom.empty() || frames.base.empty() ||
      frames.map == frames.odom || frames.map == frames.base ||
      frames.odom == frames.base) {
    return Result<RosOutputBatch>::failure(
        conversionError("canonical frame names are invalid"));
  }
  if ((snapshot.map.has_value() || snapshot.occupancy.has_value()) &&
      !snapshot.trajectory.has_value()) {
    return Result<RosOutputBatch>::failure(
        conversionError("map outputs require a trajectory revision"));
  }
  if (snapshot.occupancy.has_value() && !snapshot.map.has_value()) {
    return Result<RosOutputBatch>::failure(
        conversionError("occupancy output requires a 3D map revision"));
  }

  RosOutputBatch result;
  const builtin_interfaces::msg::Time now = publication_time;
  std::map<KeyframeId, const LocalMapFrame*> frames_by_id;
  std::vector<const LocalMapFrame*> frames_by_time;
  frames_by_time.reserve(snapshot.committed_frames.size());
  for (const LocalMapFrame& frame : snapshot.committed_frames) {
    if (frame.timestamp_ns <= 0 ||
        !frames_by_id.emplace(frame.keyframe_id, &frame).second) {
      return Result<RosOutputBatch>::failure(conversionError(
          "committed frames contain an invalid timestamp or id"));
    }
    frames_by_time.push_back(&frame);
  }
  std::sort(frames_by_time.begin(), frames_by_time.end(),
            [](const auto* first, const auto* second) {
              return first->timestamp_ns < second->timestamp_ns;
            });

  if (snapshot.trajectory.has_value()) {
    const TrajectoryRevision& trajectory = *snapshot.trajectory;
    result.trajectory_revision = trajectory.revision_id;
    if (trajectory.revision_id == 0U || frames_by_time.empty()) {
      return Result<RosOutputBatch>::failure(
          conversionError("trajectory revision has no committed frames"));
    }

    nav_msgs::msg::Path path;
    path.header.frame_id = frames.map;
    path.header.stamp = now;
    path.poses.reserve(frames_by_time.size());
    for (const LocalMapFrame* frame : frames_by_time) {
      const auto pose =
          trajectory.T_map_base_by_keyframe.find(frame->keyframe_id);
      if (pose == trajectory.T_map_base_by_keyframe.end()) {
        return Result<RosOutputBatch>::failure(
            conversionError("trajectory is missing a committed keyframe pose"));
      }
      geometry_msgs::msg::PoseStamped stamped;
      stamped.header.frame_id = frames.map;
      stamped.header.stamp = toRosTime(frame->timestamp_ns);
      stamped.pose = toRosPose(pose->second);
      path.poses.push_back(std::move(stamped));
    }
    result.path = std::move(path);

    const LocalMapFrame& latest = *frames_by_time.back();
    const Pose3D& T_map_base =
        trajectory.T_map_base_by_keyframe.at(latest.keyframe_id);
    const auto measurement_stamp = toRosTime(latest.timestamp_ns);
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.frame_id = frames.map;
    pose.header.stamp = measurement_stamp;
    pose.pose.pose = toRosPose(T_map_base);
    pose.pose.covariance = toRosCovariance(latest.odom_covariance);
    result.pose = pose;

    nav_msgs::msg::Odometry odometry;
    odometry.header = pose.header;
    odometry.child_frame_id = frames.base;
    odometry.pose = pose.pose;
    result.odometry = std::move(odometry);

    const Pose3D T_map_odom = Pose3D::fromIsometry(
        T_map_base.toIsometry() * latest.T_odom_base.toIsometry().inverse());
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = frames.map;
    transform.header.stamp = now;
    transform.child_frame_id = frames.odom;
    transform.transform = toRosTransform(T_map_odom);
    result.map_to_odom = std::move(transform);

    for (std::size_t index = 0;
         index < snapshot.accepted_loop_constraints.size(); ++index) {
      const RelativeConstraint& loop =
          snapshot.accepted_loop_constraints[index];
      if (loop.type != ConstraintType::Loop) continue;
      const auto from = trajectory.T_map_base_by_keyframe.find(loop.from);
      const auto to = trajectory.T_map_base_by_keyframe.find(loop.to);
      if (from == trajectory.T_map_base_by_keyframe.end() ||
          to == trajectory.T_map_base_by_keyframe.end()) {
        return Result<RosOutputBatch>::failure(
            conversionError("loop constraint references a missing pose"));
      }
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = frames.map;
      marker.header.stamp = now;
      marker.ns = "accepted_loops";
      marker.id = static_cast<std::int32_t>(index);
      marker.type = visualization_msgs::msg::Marker::LINE_LIST;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = 0.04;
      marker.color.r = 0.1F;
      marker.color.g = 1.0F;
      marker.color.b = 0.2F;
      marker.color.a = 1.0F;
      marker.points = {pointFromPose(from->second), pointFromPose(to->second)};
      result.loop_markers.markers.push_back(std::move(marker));
    }
  }

  if (snapshot.map.has_value()) {
    if (snapshot.map->revision_id != result.trajectory_revision ||
        snapshot.map->frame_id != frames.map) {
      return Result<RosOutputBatch>::failure(conversionError(
          "3D map revision or frame does not match trajectory"));
    }
    result.map_revision = snapshot.map->revision_id;
    result.map_points = toRosPointCloud(*snapshot.map, now);
  }
  if (snapshot.occupancy.has_value()) {
    const std::size_t expected_cells =
        static_cast<std::size_t>(snapshot.occupancy->width) *
        snapshot.occupancy->height;
    if (snapshot.occupancy->revision_id != result.map_revision ||
        snapshot.occupancy->frame_id != frames.map ||
        snapshot.occupancy->cells.size() != expected_cells) {
      return Result<RosOutputBatch>::failure(conversionError(
          "occupancy revision, frame, or dimensions are invalid"));
    }
    result.occupancy = toRosOccupancy(*snapshot.occupancy, now);
  }
  return Result<RosOutputBatch>::success(std::move(result));
}

}  // namespace zkyd::slam_node
