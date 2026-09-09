#pragma once

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <visualization_msgs/msg/marker_array.hpp>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/engine/outputs.hpp"

namespace zkyd::slam_node {

// Canonicalize sensor-frame points once, before all engine plugins.
Status transformCloudToBase(LocalMapFrame& frame, const Pose3D& T_base_cloud);

struct FrameNames {
  std::string map = "map";
  std::string odom = "odom";
  std::string base = "base_link";
  std::string lidar = "lidar_link";
  std::string imu = "imu_link";
};

struct PluginClassIds {
  std::string source;
  std::string detector;
  std::string registration;
  std::string backend;
  std::string global_map;
  std::string projection;
};

struct RosOutputBatch {
  RevisionId trajectory_revision = 0;
  RevisionId map_revision = 0;
  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pose;
  std::optional<nav_msgs::msg::Odometry> odometry;
  std::optional<nav_msgs::msg::Path> path;
  std::optional<sensor_msgs::msg::PointCloud2> map_points;
  std::optional<nav_msgs::msg::OccupancyGrid> occupancy;
  visualization_msgs::msg::MarkerArray loop_markers;
  std::optional<geometry_msgs::msg::TransformStamped> map_to_odom;
};

Result<RosOutputBatch> makeRosOutputBatch(const EngineOutputSnapshot& snapshot,
                                          const FrameNames& frames,
                                          const rclcpp::Time& publication_time);

}  // namespace zkyd::slam_node
