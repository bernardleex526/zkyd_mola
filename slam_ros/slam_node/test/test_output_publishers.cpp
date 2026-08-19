#include <gtest/gtest.h>

#include <chrono>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <memory>
#include <optional>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/msg/system_status.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>

#include "zkyd_mola/slam_node/diagnostics_publisher.hpp"
#include "zkyd_mola/slam_node/output_publishers.hpp"
#include "zkyd_mola/slam_node/tf_publisher.hpp"

namespace {

using namespace std::chrono_literals;
using namespace zkyd;
using namespace zkyd::slam_node;

class RosContext final : public ::testing::Environment {
 public:
  void SetUp() override {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  void TearDown() override {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
};

::testing::Environment* const environment =
    ::testing::AddGlobalTestEnvironment(new RosContext());

RosOutputBatch outputBatch() {
  RosOutputBatch batch;
  batch.trajectory_revision = 3;
  batch.map_revision = 3;
  geometry_msgs::msg::PoseWithCovarianceStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp.sec = 1;
  pose.pose.pose.orientation.w = 1.0;
  batch.pose = pose;
  nav_msgs::msg::Odometry odometry;
  odometry.header = pose.header;
  odometry.child_frame_id = "base_link";
  odometry.pose = pose.pose;
  batch.odometry = odometry;
  nav_msgs::msg::Path path;
  path.header = pose.header;
  batch.path = path;
  sensor_msgs::msg::PointCloud2 points;
  points.header = pose.header;
  points.width = 1;
  points.height = 1;
  batch.map_points = points;
  nav_msgs::msg::OccupancyGrid occupancy;
  occupancy.header = pose.header;
  occupancy.info.width = 1;
  occupancy.info.height = 1;
  occupancy.data = {0};
  batch.occupancy = occupancy;
  geometry_msgs::msg::TransformStamped transform;
  transform.header = pose.header;
  transform.child_frame_id = "odom";
  transform.transform.rotation.w = 1.0;
  batch.map_to_odom = transform;
  return batch;
}

TEST(OutputPublishers, LifecycleQosTfDiagnosticsAndStatusAreObservable) {
  auto lifecycle =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("output_fixture");
  auto observer = std::make_shared<rclcpp::Node>("output_observer");
  OutputPublishers outputs(*lifecycle);
  TfPublisher tf(*lifecycle);
  DiagnosticsPublisher diagnostics(*lifecycle);

  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pose;
  std::optional<nav_msgs::msg::Path> path;
  std::optional<sensor_msgs::msg::PointCloud2> points;
  std::optional<nav_msgs::msg::OccupancyGrid> map;
  std::optional<tf2_msgs::msg::TFMessage> transforms;
  std::optional<diagnostic_msgs::msg::DiagnosticArray> diagnostic;
  std::optional<slam_interfaces::msg::SystemStatus> status;
  const auto pose_sub = observer->create_subscription<
      geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/slam/pose", rclcpp::QoS(10).reliable(),
      [&](const geometry_msgs::msg::PoseWithCovarianceStamped& message) {
        pose = message;
      });
  const auto path_sub = observer->create_subscription<nav_msgs::msg::Path>(
      "/slam/path", rclcpp::QoS(1).reliable().transient_local(),
      [&](const nav_msgs::msg::Path& message) { path = message; });
  const auto points_sub =
      observer->create_subscription<sensor_msgs::msg::PointCloud2>(
          "/slam/map_points", rclcpp::QoS(1).reliable().transient_local(),
          [&](const sensor_msgs::msg::PointCloud2& message) {
            points = message;
          });
  const auto map_sub =
      observer->create_subscription<nav_msgs::msg::OccupancyGrid>(
          "/map", rclcpp::QoS(1).reliable().transient_local(),
          [&](const nav_msgs::msg::OccupancyGrid& message) { map = message; });
  const auto tf_sub = observer->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100),
      [&](const tf2_msgs::msg::TFMessage& message) { transforms = message; });
  const auto diagnostics_sub =
      observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(10).reliable(),
          [&](const diagnostic_msgs::msg::DiagnosticArray& message) {
            diagnostic = message;
          });
  const auto status_sub =
      observer->create_subscription<slam_interfaces::msg::SystemStatus>(
          "/slam/status", rclcpp::QoS(1).reliable().transient_local(),
          [&](const slam_interfaces::msg::SystemStatus& message) {
            status = message;
          });

  EXPECT_FALSE(outputs.publish(outputBatch()).isOk());
  ASSERT_TRUE(outputs.activate().isOk());
  ASSERT_TRUE(tf.activate().isOk());
  ASSERT_TRUE(diagnostics.activate().isOk());
  ASSERT_TRUE(outputs.publish(outputBatch()).isOk());
  ASSERT_TRUE(tf.publish(*outputBatch().map_to_odom).isOk());

  DiagnosticsInput input;
  input.mode = slam_interfaces::msg::SystemStatus::MODE_MAPPING;
  input.lifecycle_state = 2;  // PRIMARY_STATE_ACTIVE, as when published
  input.frames.map = "map";
  input.snapshot.session_state.accepted_frames = 2;
  input.snapshot.session_state.trajectory_revision = 3;
  input.snapshot.session_state.map_revision = 3;
  input.snapshot.metrics.loop_queue_depth = 1;
  input.snapshot.metrics.backend_queue_depth = 2;
  input.snapshot.metrics.map_queue_depth = 3;
  input.plugin_class_ids.source = "zkyd_mola/FastLio2Adapter";
  input.tf_available = true;
  input.tf_age_ms = 5;
  ASSERT_TRUE(
      diagnostics.publish(input, rclcpp::Time(2, 0, RCL_ROS_TIME)).isOk());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(lifecycle->get_node_base_interface());
  executor.add_node(observer);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline &&
         (!pose || !path || !points || !map || !transforms || !diagnostic ||
          !status)) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }

  ASSERT_TRUE(pose.has_value());
  ASSERT_TRUE(path.has_value());
  ASSERT_TRUE(points.has_value());
  ASSERT_TRUE(map.has_value());
  ASSERT_TRUE(transforms.has_value());
  ASSERT_TRUE(diagnostic.has_value());
  ASSERT_TRUE(status.has_value());
  EXPECT_EQ(status->trajectory_revision, 3U);
  EXPECT_EQ(status->accepted_frames, 2U);
  EXPECT_EQ(status->source_plugin_class_id, "zkyd_mola/FastLio2Adapter");
  const auto has_diagnostic = [&](const std::string& key,
                                  const std::string& value) {
    for (const auto& item : diagnostic->status.front().values) {
      if (item.key == key && item.value == value) return true;
    }
    return false;
  };
  EXPECT_TRUE(has_diagnostic("loop_queue_depth", "1"));
  EXPECT_TRUE(has_diagnostic("backend_queue_depth", "2"));
  EXPECT_TRUE(has_diagnostic("map_queue_depth", "3"));
  ASSERT_FALSE(transforms->transforms.empty());
  EXPECT_EQ(transforms->transforms.front().header.frame_id, "map");
  EXPECT_EQ(transforms->transforms.front().child_frame_id, "odom");

  const auto path_endpoints =
      lifecycle->get_publishers_info_by_topic("/slam/path");
  const auto map_endpoints = lifecycle->get_publishers_info_by_topic("/map");
  ASSERT_EQ(path_endpoints.size(), 1U);
  ASSERT_EQ(map_endpoints.size(), 1U);
  EXPECT_EQ(path_endpoints.front().qos_profile().durability(),
            rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(map_endpoints.front().qos_profile().durability(),
            rclcpp::DurabilityPolicy::TransientLocal);

  EXPECT_TRUE(diagnostics.deactivate().isOk());
  EXPECT_TRUE(tf.deactivate().isOk());
  EXPECT_TRUE(outputs.deactivate().isOk());
  static_cast<void>(pose_sub);
  static_cast<void>(path_sub);
  static_cast<void>(points_sub);
  static_cast<void>(map_sub);
  static_cast<void>(tf_sub);
  static_cast<void>(diagnostics_sub);
  static_cast<void>(status_sub);
}

// Pure validation test: exercises the odom->base_link path of TfPublisher
// through status codes and state, without depending on any DDS delivery.
TEST(TfPublisher, OdomToBaseRequiresActivationAndStrictlyIncreasingStamps) {
  auto lifecycle =
      std::make_shared<rclcpp_lifecycle::LifecycleNode>("tf_fixture");
  TfPublisher tf(*lifecycle);

  nav_msgs::msg::Odometry odometry;
  odometry.header.frame_id = "odom";
  odometry.child_frame_id = "base_link";
  odometry.pose.pose.orientation.w = 1.0;

  // Nothing is published before activate().
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidState);
  EXPECT_FALSE(tf.active());
  EXPECT_FALSE(tf.hasPublishedOdomToBase());

  ASSERT_TRUE(tf.activate().isOk());

  // Non-positive timestamp is invalid.
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidData);

  // Empty/alias frame ids are invalid.
  odometry.header.stamp.sec = 1;
  odometry.header.frame_id.clear();
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidData);
  odometry.header.frame_id = "odom";
  odometry.child_frame_id = "odom";
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidData);
  odometry.child_frame_id = "base_link";
  EXPECT_FALSE(tf.hasPublishedOdomToBase());

  // First valid message is broadcast.
  ASSERT_TRUE(tf.publishOdomToBase(odometry).isOk());
  EXPECT_TRUE(tf.hasPublishedOdomToBase());
  EXPECT_EQ(tf.lastOdomToBaseTime().nanoseconds(), 1'000'000'000LL);

  // Equal timestamp is not strictly increasing: dropped.
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidData);
  // Older timestamp is dropped.
  odometry.header.stamp.sec = 0;
  odometry.header.stamp.nanosec = 900'000'000U;
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidData);
  EXPECT_EQ(tf.lastOdomToBaseTime().nanoseconds(), 1'000'000'000LL);

  // Newer timestamp is broadcast.
  odometry.header.stamp.sec = 2;
  odometry.header.stamp.nanosec = 0;
  ASSERT_TRUE(tf.publishOdomToBase(odometry).isOk());
  EXPECT_EQ(tf.lastOdomToBaseTime().seconds(), 2.0);

  // After deactivate nothing is broadcast either.
  ASSERT_TRUE(tf.deactivate().isOk());
  EXPECT_EQ(tf.publishOdomToBase(odometry).code, ErrorCode::InvalidState);
}

}  // namespace
