#include <gtest/gtest.h>

#include <rclcpp/time.hpp>

#include "zkyd_mola/engine/outputs.hpp"
#include "zkyd_mola/slam_node/ros_conversions.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::slam_node;

LocalMapFrame frame(KeyframeId id, TimestampNs stamp, double odom_x) {
  LocalMapFrame result;
  result.keyframe_id = id;
  result.timestamp_ns = stamp;
  result.odom_frame = "odom";
  result.base_frame = "base_link";
  result.cloud_frame = "body";
  result.T_odom_base.t.x() = odom_x;
  result.local_cloud.points.push_back({0.0F, 0.0F, 0.0F, 1.0F});
  result.odom_covariance.setZero();
  for (Eigen::Index index = 0; index < 6; ++index) {
    result.odom_covariance(index, index) = static_cast<double>(index + 1);
  }
  return result;
}

TEST(RosConversions, BuildsRevisionConsistentOutputsInTimestampOrder) {
  EngineOutputSnapshot snapshot;
  snapshot.committed_frames = {
      frame(2, 2'000'000'000LL, 20.0),
      frame(1, 1'000'000'000LL, 10.0),
  };

  TrajectoryRevision trajectory;
  trajectory.revision_id = 7;
  Pose3D first;
  first.t.x() = 100.0;
  Pose3D second;
  second.t.x() = 110.0;
  trajectory.T_map_base_by_keyframe.emplace(1, first);
  trajectory.T_map_base_by_keyframe.emplace(2, second);
  snapshot.trajectory = trajectory;

  MapRevision map;
  map.revision_id = 7;
  map.frame_id = "map";
  map.points.points.push_back({1.0F, 2.0F, 3.0F, 4.0F});
  snapshot.map = map;

  OccupancyGrid2D occupancy;
  occupancy.revision_id = 7;
  occupancy.frame_id = "map";
  occupancy.resolution_m = 0.5;
  occupancy.width = 2;
  occupancy.height = 1;
  occupancy.cells = {0, 100};
  snapshot.occupancy = occupancy;

  RelativeConstraint loop;
  loop.type = ConstraintType::Loop;
  loop.from = 1;
  loop.to = 2;
  snapshot.accepted_loop_constraints.push_back(loop);

  FrameNames frames;
  const auto converted =
      makeRosOutputBatch(snapshot, frames, rclcpp::Time(3, 0, RCL_ROS_TIME));

  ASSERT_TRUE(converted.ok()) << converted.status.message;
  ASSERT_TRUE(converted.value->pose.has_value());
  ASSERT_TRUE(converted.value->odometry.has_value());
  ASSERT_TRUE(converted.value->path.has_value());
  ASSERT_TRUE(converted.value->map_points.has_value());
  ASSERT_TRUE(converted.value->occupancy.has_value());
  ASSERT_TRUE(converted.value->map_to_odom.has_value());
  EXPECT_EQ(converted.value->pose->header.frame_id, "map");
  EXPECT_EQ(converted.value->pose->header.stamp.sec, 2);
  EXPECT_DOUBLE_EQ(converted.value->pose->pose.pose.position.x, 110.0);
  EXPECT_DOUBLE_EQ(converted.value->odometry->pose.covariance[0], 4.0);
  EXPECT_DOUBLE_EQ(converted.value->odometry->pose.covariance[7], 5.0);
  EXPECT_DOUBLE_EQ(converted.value->odometry->pose.covariance[14], 6.0);
  EXPECT_DOUBLE_EQ(converted.value->odometry->pose.covariance[21], 1.0);
  ASSERT_EQ(converted.value->path->poses.size(), 2U);
  EXPECT_EQ(converted.value->path->poses[0].header.stamp.sec, 1);
  EXPECT_EQ(converted.value->path->poses[1].header.stamp.sec, 2);
  EXPECT_DOUBLE_EQ(converted.value->path->poses[0].pose.position.x, 100.0);
  EXPECT_DOUBLE_EQ(converted.value->path->poses[1].pose.position.x, 110.0);
  EXPECT_EQ(converted.value->map_points->width, 1U);
  EXPECT_EQ(converted.value->occupancy->info.width, 2U);
  EXPECT_EQ(converted.value->occupancy->data, occupancy.cells);
  EXPECT_EQ(converted.value->map_to_odom->header.stamp.sec, 3);
  EXPECT_EQ(converted.value->map_to_odom->header.frame_id, "map");
  EXPECT_EQ(converted.value->map_to_odom->child_frame_id, "odom");
  EXPECT_DOUBLE_EQ(converted.value->map_to_odom->transform.translation.x, 90.0);
  ASSERT_EQ(converted.value->loop_markers.markers.size(), 1U);
  ASSERT_EQ(converted.value->loop_markers.markers.front().points.size(), 2U);
}

TEST(RosConversions, RejectsMixedRevisionsAndMissingTrajectoryKeys) {
  EngineOutputSnapshot snapshot;
  snapshot.committed_frames = {frame(1, 1'000'000'000LL, 0.0)};
  TrajectoryRevision trajectory;
  trajectory.revision_id = 1;
  snapshot.trajectory = trajectory;
  MapRevision map;
  map.revision_id = 2;
  snapshot.map = map;

  const auto converted = makeRosOutputBatch(snapshot, FrameNames{},
                                            rclcpp::Time(3, 0, RCL_ROS_TIME));

  EXPECT_FALSE(converted.ok());
  EXPECT_EQ(converted.status.code, ErrorCode::InvalidData);
}

}  // namespace


namespace {
TEST(SourceCloudExtrinsics, NormalizesBeforeSubmapAndGlobalMapConsumers) {
  auto input = frame(1, 1000, 9.0);
  input.local_cloud.points = {{1,2,3,4}};
  Pose3D extrinsic;
  extrinsic.t = Eigen::Vector3d(1,0,0);
  extrinsic.q = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ());
  ASSERT_TRUE(transformCloudToBase(input, extrinsic).isOk());
  EXPECT_EQ(input.cloud_frame, "base_link");
  EXPECT_NEAR(input.local_cloud.points[0].x, -1.0, 1e-6);
  EXPECT_NEAR(input.local_cloud.points[0].y, 1.0, 1e-6);
  EXPECT_FLOAT_EQ(input.local_cloud.points[0].z, 3.0);
  EXPECT_FLOAT_EQ(input.local_cloud.points[0].intensity, 4.0);
  EXPECT_DOUBLE_EQ(input.T_odom_base.t.x(), 9.0);
}
}


TEST(SourceCloudExtrinsics, TransformsObservationOriginWithCloud) {
  zkyd::LocalMapFrame frame;
  frame.base_frame = "base";
  frame.cloud_frame = "sensor";
  frame.observation_origin = Eigen::Vector3d(.5, .5, .5);
  zkyd::Pose3D extrinsic;
  extrinsic.t = Eigen::Vector3d(1., 0., 0.);
  extrinsic.q = Eigen::Quaterniond(Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ()));
  ASSERT_TRUE(zkyd::slam_node::transformCloudToBase(frame, extrinsic).isOk());
  ASSERT_TRUE(frame.observation_origin);
  EXPECT_NEAR(frame.observation_origin->x(), .5, 1e-9);
  EXPECT_NEAR(frame.observation_origin->y(), .5, 1e-9);
  EXPECT_NEAR(frame.observation_origin->z(), .5, 1e-9);
}
