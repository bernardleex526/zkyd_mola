#include <gtest/gtest.h>

#include <pluginlib/class_loader.hpp>

#include "test_support.hpp"
#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"
#include "zkyd_mola/provider_source/provider_session_gate.hpp"
#include "zkyd_mola/provider_source/remote_provider_source.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <slam_interfaces/msg/provider_localization_pose_v1.hpp>
#include <string>
#include <thread>
#include <vector>
#include <atomic>

namespace {

using namespace zkyd;
using namespace zkyd::provider_source;
using namespace zkyd::provider_source::test;
using namespace std::chrono_literals;

TEST(ProviderFrameConversion, MapsAllFieldsAndKeepsStampEquality) {
  auto message = frame(3, 42, 1'500'000'000);
  message.odom_pose.pose.position.x = 1.5;
  message.odom_pose.pose.position.y = 2.5;
  message.odom_pose.pose.position.z = 3.5;

  auto converted = convertProviderFrame(message);

  ASSERT_TRUE(converted.ok()) << converted.status.message;
  const LocalMapFrame& result = *converted.value;
  EXPECT_EQ(result.keyframe_id, 42U);
  EXPECT_EQ(result.timestamp_ns, 1'500'000'000);
  EXPECT_EQ(result.odom_frame, "odom");
  EXPECT_EQ(result.base_frame, "base_link");
  EXPECT_EQ(result.cloud_frame, "lidar_link");
  EXPECT_DOUBLE_EQ(result.T_odom_base.t.x(), 1.5);
  EXPECT_DOUBLE_EQ(result.T_odom_base.t.y(), 2.5);
  EXPECT_DOUBLE_EQ(result.T_odom_base.t.z(), 3.5);
  EXPECT_DOUBLE_EQ(result.T_odom_base.q.w(), 1.0);
  // ROS covariance order [Tx Ty Tz Rx Ry Rz] becomes [Rx Ry Rz Tx Ty Tz];
  // the ROS diagonal 1..6 maps to the core diagonal 4 5 6 1 2 3.
  EXPECT_DOUBLE_EQ(result.odom_covariance(0, 0), 4.0);
  EXPECT_DOUBLE_EQ(result.odom_covariance(3, 3), 1.0);
  EXPECT_DOUBLE_EQ(result.odom_covariance(5, 5), 3.0);
  ASSERT_EQ(result.local_cloud.points.size(), 1U);
  EXPECT_FLOAT_EQ(result.local_cloud.points[0].x, 1.0F);
  EXPECT_FLOAT_EQ(result.local_cloud.points[0].y, 2.0F);
  EXPECT_FLOAT_EQ(result.local_cloud.points[0].z, 3.0F);
  EXPECT_FLOAT_EQ(result.local_cloud.points[0].intensity, 4.0F);
  EXPECT_FLOAT_EQ(result.quality, 1.0F);
}

TEST(ProviderFrameConversion, RejectsUnsupportedContractMinor) {
  auto message = frame(0, 0, 1'000'000'000);
  message.contract_minor = 1;
  auto converted = convertProviderFrame(message);
  EXPECT_FALSE(converted.ok());
  EXPECT_NE(converted.status.message.find("contract_minor"),
            std::string::npos);
}

TEST(ProviderFrameConversion, RejectsForbiddenAndEmptyFrameNames) {
  auto empty_odom = frame(0, 0, 1'000'000'000);
  empty_odom.odom_frame.clear();
  EXPECT_FALSE(convertProviderFrame(empty_odom).ok());

  auto alias_odom = frame(0, 0, 1'000'000'000);
  alias_odom.odom_frame = "camera_init";
  auto odom_result = convertProviderFrame(alias_odom);
  EXPECT_FALSE(odom_result.ok());
  EXPECT_NE(odom_result.status.message.find("forbidden"), std::string::npos);

  auto alias_base = frame(0, 0, 1'000'000'000);
  alias_base.base_frame = "body";
  EXPECT_FALSE(convertProviderFrame(alias_base).ok());

  auto alias_cloud = frame(0, 0, 1'000'000'000);
  alias_cloud.local_cloud.header.frame_id = "camera_init";
  EXPECT_FALSE(convertProviderFrame(alias_cloud).ok());

  auto same_frames = frame(0, 0, 1'000'000'000);
  same_frames.base_frame = same_frames.odom_frame;
  auto same_result = convertProviderFrame(same_frames);
  EXPECT_FALSE(same_result.ok());
  EXPECT_NE(same_result.status.message.find("distinct"), std::string::npos);
}

TEST(ProviderFrameConversion, RejectsNonFinitePoseAndQuality) {
  auto nan_position = frame(0, 0, 1'000'000'000);
  nan_position.odom_pose.pose.position.x = std::nan("");
  EXPECT_FALSE(convertProviderFrame(nan_position).ok());

  auto nan_quaternion = frame(0, 0, 1'000'000'000);
  nan_quaternion.odom_pose.pose.orientation.w = std::nan("");
  EXPECT_FALSE(convertProviderFrame(nan_quaternion).ok());

  auto unnormalized = frame(0, 0, 1'000'000'000);
  unnormalized.odom_pose.pose.orientation.x = 1.0;
  unnormalized.odom_pose.pose.orientation.w = 1.0;
  auto quaternion_result = convertProviderFrame(unnormalized);
  EXPECT_FALSE(quaternion_result.ok());
  EXPECT_NE(quaternion_result.status.message.find("normalized"),
            std::string::npos);

  auto nan_covariance = frame(0, 0, 1'000'000'000);
  nan_covariance.odom_pose.covariance[0] = std::nan("");
  EXPECT_FALSE(convertProviderFrame(nan_covariance).ok());

  auto nan_quality = frame(0, 0, 1'000'000'000);
  nan_quality.quality = std::nan("");
  EXPECT_FALSE(convertProviderFrame(nan_quality).ok());

  auto inf_quality = frame(0, 0, 1'000'000'000);
  inf_quality.quality = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(convertProviderFrame(inf_quality).ok());

  auto out_of_range_quality = frame(0, 0, 1'000'000'000);
  out_of_range_quality.quality = 2.0F;
  auto quality_result = convertProviderFrame(out_of_range_quality);
  EXPECT_FALSE(quality_result.ok());
  EXPECT_NE(quality_result.status.message.find("quality"), std::string::npos);

  auto negative_quality = frame(0, 0, 1'000'000'000);
  negative_quality.quality = -0.5F;
  auto negative_result = convertProviderFrame(negative_quality);
  EXPECT_FALSE(negative_result.ok());
  EXPECT_NE(negative_result.status.message.find("quality"), std::string::npos);
}

TEST(ProviderFrameConversion, RejectsCloudStampMismatch) {
  auto mismatch = frame(0, 0, 1'000'000'000);
  mismatch.local_cloud.header.stamp.nanosec = 500'000'000U;
  auto nanosec_result = convertProviderFrame(mismatch);
  EXPECT_FALSE(nanosec_result.ok());
  EXPECT_NE(nanosec_result.status.message.find("stamp"), std::string::npos);

  auto sec_mismatch = frame(0, 0, 1'000'000'000);
  sec_mismatch.local_cloud.header.stamp.sec = 2;
  sec_mismatch.local_cloud.header.stamp.nanosec = 0;
  auto sec_result = convertProviderFrame(sec_mismatch);
  EXPECT_FALSE(sec_result.ok());
  EXPECT_NE(sec_result.status.message.find("stamp"), std::string::npos);
}

TEST(ProviderFrameConversion, RejectsInvalidMeasurementStamps) {
  auto negative = frame(0, 0, 0);
  negative.measurement_stamp.sec = -1;
  negative.measurement_stamp.nanosec = 0;
  EXPECT_FALSE(convertProviderFrame(negative).ok());

  auto overflow_nanosec = frame(0, 0, 0);
  overflow_nanosec.measurement_stamp.sec = 0;
  overflow_nanosec.measurement_stamp.nanosec = 1'000'000'000U;
  EXPECT_FALSE(convertProviderFrame(overflow_nanosec).ok());

  auto zero = frame(0, 0, 0);
  zero.measurement_stamp.sec = 0;
  zero.measurement_stamp.nanosec = 0;
  EXPECT_FALSE(convertProviderFrame(zero).ok());
}

TEST(ProviderFrameConversion, RejectsInvalidPointCloudLayouts) {
  auto missing_z = frame(0, 0, 1'000'000'000);
  missing_z.local_cloud.fields.pop_back();
  missing_z.local_cloud.fields.pop_back();
  EXPECT_FALSE(convertProviderFrame(missing_z).ok());

  auto wrong_x_type = frame(0, 0, 1'000'000'000);
  wrong_x_type.local_cloud.fields[0].datatype =
      sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_FALSE(convertProviderFrame(wrong_x_type).ok());

  auto wrong_intensity_type = frame(0, 0, 1'000'000'000);
  wrong_intensity_type.local_cloud.fields[3].datatype =
      sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_FALSE(convertProviderFrame(wrong_intensity_type).ok());

  auto empty_cloud = frame(0, 0, 1'000'000'000);
  empty_cloud.local_cloud.width = 0;
  empty_cloud.local_cloud.height = 0;
  empty_cloud.local_cloud.data.clear();
  EXPECT_FALSE(convertProviderFrame(empty_cloud).ok());

  auto truncated = frame(0, 0, 1'000'000'000);
  truncated.local_cloud.data.resize(4);
  EXPECT_FALSE(convertProviderFrame(truncated).ok());
}

TEST(ProviderFrameConversion, RejectsNonFinitePointsAndMapsOptionalIntensity) {
  auto nan_point = frame(0, 0, 1'000'000'000);
  sensor_msgs::PointCloud2Iterator<float> x(nan_point.local_cloud, "x");
  *x = std::nan("");
  EXPECT_FALSE(convertProviderFrame(nan_point).ok());

  auto without_intensity = frame(0, 0, 1'000'000'000);
  without_intensity.local_cloud = cloud(1'000'000'000, "lidar_link", 1.0F, false);
  auto converted = convertProviderFrame(without_intensity);
  ASSERT_TRUE(converted.ok()) << converted.status.message;
  ASSERT_EQ(converted.value->local_cloud.points.size(), 1U);
  EXPECT_FLOAT_EQ(converted.value->local_cloud.points[0].intensity, 0.0F);
}

ProviderSessionConfig gateConfig(TimestampNs timeout_ns = 1'000'000'000) {
  ProviderSessionConfig config;
  config.heartbeat_timeout_ns = timeout_ns;
  return config;
}

TEST(ProviderSessionGate, RejectsFramesBeforeHandshake) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  auto result = gate.acceptFrame(frame(0, 0, 1'000'000'000), 100);
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidState);
  EXPECT_NE(result.status.message.find("handshake"), std::string::npos);
  EXPECT_EQ(gate.metrics().frames_rejected, 1U);
}

TEST(ProviderSessionGate, HandshakeThenAcceptMatchingFrames) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);
  auto result = gate.acceptFrame(frame(0, 0, 1'000'000'000), 200);
  ASSERT_TRUE(result.ok()) << result.status.message;
  EXPECT_EQ(result.value->keyframe_id, 0U);
  EXPECT_EQ(result.value->timestamp_ns, 1'000'000'000);
  EXPECT_EQ(gate.metrics().frames_accepted, 1U);
  EXPECT_EQ(gate.metrics().statuses_accepted, 1U);
  const ModuleHealth health = gate.health(300);
  EXPECT_EQ(health.state, HealthState::Healthy);
}

TEST(ProviderSessionGate, RejectsIdentityMismatch) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);

  auto other_provider = frame(0, 0, 1'000'000'000);
  other_provider.provider_id = "other-provider";
  auto provider_result = gate.acceptFrame(other_provider, 200);
  EXPECT_FALSE(provider_result.ok());
  EXPECT_NE(provider_result.status.message.find("identity"), std::string::npos);

  auto other_instance = frame(0, 0, 2'000'000'000);
  other_instance.provider_instance = "provider-2";
  EXPECT_FALSE(gate.acceptFrame(other_instance, 200).ok());
  EXPECT_EQ(gate.metrics().frames_rejected, 2U);
}

TEST(ProviderSessionGate, RejectsSessionMismatch) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0, "session-1"), 100);
  auto result = gate.acceptFrame(frame(0, 0, 1'000'000'000, "session-2"), 200);
  EXPECT_FALSE(result.ok());
  EXPECT_NE(result.status.message.find("session"), std::string::npos);
}

TEST(ProviderSessionGate, DiscardsStaleRevisionFrames) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(2), 100);
  auto result = gate.acceptFrame(frame(1, 0, 1'000'000'000), 200);
  EXPECT_FALSE(result.ok());
  EXPECT_NE(result.status.message.find("stale"), std::string::npos);
  EXPECT_EQ(gate.metrics().unhandshaked_revision_frames, 0U);
  EXPECT_EQ(gate.metrics().frames_rejected, 1U);
}

TEST(ProviderSessionGate, HigherRevisionWithoutHandshakeErrors) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(1), 100);
  ASSERT_TRUE(gate.acceptFrame(frame(1, 0, 1'000'000'000), 200).ok());

  auto result = gate.acceptFrame(frame(2, 0, 2'000'000'000), 300);
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidState);
  EXPECT_NE(result.status.message.find("revision"), std::string::npos);
  EXPECT_EQ(gate.metrics().unhandshaked_revision_frames, 1U);

  const ModuleHealth errored = gate.health(400);
  EXPECT_EQ(errored.state, HealthState::Error);
  EXPECT_NE(errored.message.find("revision"), std::string::npos);

  // A same-stream (same session, same revision) heartbeat must NOT clear
  // the sticky protocol error.
  gate.acceptStatus(status(1), 450);
  EXPECT_EQ(gate.health(500).state, HealthState::Error);

  // A status handshake for the newer revision clears the error and starts
  // a new sequence stream.
  gate.acceptStatus(status(2), 500);
  const ModuleHealth recovered = gate.health(600);
  EXPECT_EQ(recovered.state, HealthState::Healthy);
  ASSERT_TRUE(gate.acceptFrame(frame(2, 0, 3'000'000'000), 700).ok());
}

TEST(ProviderSessionGate, OlderStatusForSameSessionIsDiscarded) {
  ProviderSessionGate gate;
  ProviderSessionConfig config = gateConfig();
  config.provider_id = "test-provider";
  ASSERT_TRUE(gate.configure(config).isOk());
  gate.acceptStatus(status(5), 100);
  gate.acceptStatus(status(4), 200);
  EXPECT_EQ(gate.metrics().statuses_discarded, 1U);
  ASSERT_TRUE(gate.acceptFrame(frame(5, 0, 1'000'000'000), 300).ok());

  auto other_provider = status(6);
  other_provider.provider_id = "other-provider";
  gate.acceptStatus(other_provider, 400);
  EXPECT_EQ(gate.metrics().statuses_discarded, 2U);
  EXPECT_EQ(gate.metrics().statuses_accepted, 1U);
}

TEST(ProviderSessionGate, NewSessionStatusResetsSequenceTracking) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(1, "session-1"), 100);
  ASSERT_TRUE(gate.acceptFrame(frame(1, 0, 1'000'000'000, "session-1"), 200)
                  .ok());

  gate.acceptStatus(status(1, "session-2"), 300);
  // The initial handshake and the new-session handshake both count.
  EXPECT_EQ(gate.metrics().session_changes, 2U);
  // Sequence tracking restarts: seq 5 of the new session is not a gap.
  ASSERT_TRUE(gate.acceptFrame(frame(1, 5, 2'000'000'000, "session-2"), 400)
                  .ok());
  EXPECT_EQ(gate.metrics().gap_events, 0U);
  auto duplicate = gate.acceptFrame(frame(1, 5, 3'000'000'000, "session-2"), 500);
  EXPECT_FALSE(duplicate.ok());
  EXPECT_EQ(gate.metrics().duplicate_frames, 1U);
}

TEST(ProviderSessionGate, SameRevisionHeartbeatKeepsSequenceTracking) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);
  // First frame of the stream establishes the sequence.
  ASSERT_TRUE(gate.acceptFrame(frame(0, 5, 1'000'000'000), 200).ok());
  EXPECT_EQ(gate.metrics().gap_events, 0U);

  // A same-session/same-revision heartbeat refreshes without resetting.
  gate.acceptStatus(status(0), 300);
  EXPECT_EQ(gate.metrics().statuses_accepted, 2U);
  auto duplicate = gate.acceptFrame(frame(0, 5, 2'000'000'000), 400);
  EXPECT_FALSE(duplicate.ok());
  EXPECT_NE(duplicate.status.message.find("duplicate"), std::string::npos);
  EXPECT_EQ(gate.metrics().duplicate_frames, 1U);
  auto older = gate.acceptFrame(frame(0, 4, 3'000'000'000), 500);
  EXPECT_FALSE(older.ok());
  EXPECT_EQ(gate.metrics().duplicate_frames, 2U);
  // The next sequence is still accepted without a gap.
  ASSERT_TRUE(gate.acceptFrame(frame(0, 6, 4'000'000'000), 600).ok());
  EXPECT_EQ(gate.metrics().gap_events, 0U);
}

TEST(ProviderSessionGate, HigherRevisionHeartbeatResetsSequenceTracking) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);
  ASSERT_TRUE(gate.acceptFrame(frame(0, 5, 1'000'000'000), 200).ok());

  // Same session, higher revision: a new stream is established.
  gate.acceptStatus(status(1), 300);
  // A lower sequence of the new stream is accepted without a gap.
  ASSERT_TRUE(gate.acceptFrame(frame(1, 0, 2'000'000'000), 400).ok());
  EXPECT_EQ(gate.metrics().gap_events, 0U);
  EXPECT_FALSE(gate.acceptFrame(frame(1, 0, 3'000'000'000), 500).ok());
  EXPECT_EQ(gate.metrics().duplicate_frames, 1U);
}

TEST(ProviderSessionGate, ProviderReportedHealthPropagatesAndRecovers) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());

  auto degraded = status(0);
  degraded.health = slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_DEGRADED;
  degraded.health_message = "provider degraded: sensor noise";
  gate.acceptStatus(degraded, 100);
  const ModuleHealth degraded_health = gate.health(200);
  EXPECT_EQ(degraded_health.state, HealthState::Degraded);
  EXPECT_NE(degraded_health.message.find("sensor noise"), std::string::npos);

  auto errored = status(0);
  errored.health = slam_interfaces::msg::ProviderRuntimeStatusV1::HEALTH_ERROR;
  errored.health_message = "provider crashed";
  gate.acceptStatus(errored, 300);
  const ModuleHealth error_health = gate.health(400);
  EXPECT_EQ(error_health.state, HealthState::Error);
  EXPECT_NE(error_health.message.find("crashed"), std::string::npos);

  // A healthy heartbeat recovers the transient provider health.
  gate.acceptStatus(status(0), 500);
  EXPECT_EQ(gate.health(600).state, HealthState::Healthy);
}

TEST(ProviderSessionGate, InvalidStatusHealthAndLifecycleAreDiscarded) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());

  auto bad_health = status(0);
  bad_health.health = 3;
  gate.acceptStatus(bad_health, 100);
  EXPECT_EQ(gate.metrics().statuses_discarded, 1U);
  EXPECT_FALSE(gate.acceptFrame(frame(0, 0, 1'000'000'000), 200).ok());

  auto bad_lifecycle = status(0);
  bad_lifecycle.lifecycle_state = 9;
  gate.acceptStatus(bad_lifecycle, 300);
  EXPECT_EQ(gate.metrics().statuses_discarded, 2U);
  EXPECT_FALSE(gate.acceptFrame(frame(0, 0, 1'000'000'000), 400).ok());
}

TEST(ProviderSessionGate, NonActiveLifecycleMarksDegradedUntilActive) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  auto inactive = status(0);
  inactive.lifecycle_state = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  gate.acceptStatus(inactive, 100);
  const ModuleHealth degraded = gate.health(200);
  EXPECT_EQ(degraded.state, HealthState::Degraded);
  EXPECT_NE(degraded.message.find("not active"), std::string::npos);

  auto active = status(0);
  active.lifecycle_state = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  gate.acceptStatus(active, 300);
  EXPECT_EQ(gate.health(400).state, HealthState::Healthy);
}

TEST(ProviderSessionGate, SequenceOverflowAtUint64MaxIsDuplicateSafe) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);

  constexpr std::uint64_t maximum = std::numeric_limits<std::uint64_t>::max();
  auto frame_at_max = frame(0, maximum, 1'000'000'000);
  ASSERT_TRUE(gate.acceptFrame(frame_at_max, 200).ok());
  EXPECT_EQ(gate.metrics().frames_accepted, 1U);

  // The same sequence is still a duplicate; no larger sequence exists.
  EXPECT_FALSE(gate.acceptFrame(frame(0, maximum, 2'000'000'000), 300).ok());
  EXPECT_EQ(gate.metrics().duplicate_frames, 1U);
  EXPECT_FALSE(gate.acceptFrame(frame(0, 0, 3'000'000'000), 400).ok());
  EXPECT_EQ(gate.metrics().duplicate_frames, 2U);
  EXPECT_EQ(gate.metrics().gap_events, 0U);
}

TEST(ProviderSessionGate, ClockRegressionMarksHeartbeatStale) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig(1000)).isOk());
  gate.acceptStatus(status(0), 100);
  EXPECT_FALSE(gate.heartbeatStale(500));
  // now < last_status: the clock moved backwards; report stale instead of
  // overflowing or claiming freshness.
  EXPECT_TRUE(gate.heartbeatStale(50));
  const ModuleHealth stale = gate.health(50);
  EXPECT_EQ(stale.state, HealthState::Degraded);
  EXPECT_NE(stale.message.find("stale"), std::string::npos);
  EXPECT_FALSE(gate.heartbeatStale(1100));
}

TEST(ProviderSessionGate, DuplicateRejectedAndGapCountedButAccepted) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);
  ASSERT_TRUE(gate.acceptFrame(frame(0, 0, 1'000'000'000), 200).ok());
  ASSERT_TRUE(gate.acceptFrame(frame(0, 1, 2'000'000'000), 300).ok());

  auto duplicate = gate.acceptFrame(frame(0, 1, 3'000'000'000), 400);
  EXPECT_FALSE(duplicate.ok());
  EXPECT_NE(duplicate.status.message.find("duplicate"), std::string::npos);
  EXPECT_EQ(gate.metrics().duplicate_frames, 1U);
  EXPECT_EQ(gate.metrics().frames_rejected, 1U);

  auto gapped = gate.acceptFrame(frame(0, 4, 4'000'000'000), 500);
  ASSERT_TRUE(gapped.ok()) << gapped.status.message;
  EXPECT_EQ(gate.metrics().gap_events, 2U);
  EXPECT_EQ(gate.metrics().frames_accepted, 3U);

  // Arbitrary first sequence is accepted without a gap.
  ProviderSessionGate second;
  ASSERT_TRUE(second.configure(gateConfig()).isOk());
  second.acceptStatus(status(0), 100);
  ASSERT_TRUE(second.acceptFrame(frame(0, 100, 1'000'000'000), 200).ok());
  EXPECT_EQ(second.metrics().gap_events, 0U);
  EXPECT_FALSE(second.acceptFrame(frame(0, 99, 2'000'000'000), 300).ok());
  EXPECT_EQ(second.metrics().duplicate_frames, 1U);
}

TEST(ProviderSessionGate, HeartbeatStaleDrivesHealth) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig(1000)).isOk());
  gate.acceptStatus(status(0), 100);
  EXPECT_FALSE(gate.heartbeatStale(500));
  const ModuleHealth healthy = gate.health(500);
  EXPECT_EQ(healthy.state, HealthState::Healthy);
  EXPECT_EQ(healthy.updated_at_ns, 100);

  EXPECT_TRUE(gate.heartbeatStale(1101));
  const ModuleHealth stale = gate.health(1101);
  EXPECT_EQ(stale.state, HealthState::Degraded);
  EXPECT_NE(stale.message.find("stale"), std::string::npos);
}

TEST(ProviderSessionGate, HealthWithoutHandshakeIsDegraded) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  EXPECT_FALSE(gate.heartbeatStale(1'000));
  const ModuleHealth health = gate.health(1'000);
  EXPECT_EQ(health.state, HealthState::Degraded);
  EXPECT_NE(health.message.find("handshake"), std::string::npos);
}

TEST(ProviderSessionGate, ResetClearsHandshakeAndMetrics) {
  ProviderSessionGate gate;
  ASSERT_TRUE(gate.configure(gateConfig()).isOk());
  gate.acceptStatus(status(0), 100);
  ASSERT_TRUE(gate.acceptFrame(frame(0, 0, 1'000'000'000), 200).ok());
  EXPECT_EQ(gate.metrics().frames_accepted, 1U);

  gate.reset();
  EXPECT_FALSE(gate.acceptFrame(frame(0, 1, 2'000'000'000), 300).ok());
  EXPECT_EQ(gate.metrics().frames_accepted, 0U);
  EXPECT_EQ(gate.metrics().frames_rejected, 1U);
  const ModuleHealth health = gate.health(400);
  EXPECT_EQ(health.state, HealthState::Degraded);
}

TEST(ProviderSessionGate, UnconfiguredGateRejectsFrames) {
  ProviderSessionGate gate;
  auto result = gate.acceptFrame(frame(0, 0, 1'000'000'000), 100);
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidState);
  gate.acceptStatus(status(0), 100);
  EXPECT_EQ(gate.metrics().statuses_accepted, 0U);
  EXPECT_FALSE(gate.heartbeatStale(1'000));
}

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

ParameterMap pluginParameters(std::int64_t heartbeat_timeout_ms = 5000) {
  ParameterMap parameters;
  parameters.emplace("provider_namespace", std::string{"slam_provider"});
  parameters.emplace("provider_id", std::string{"test-provider"});
  parameters.emplace("provider_instance", std::string{"provider-1"});
  parameters.emplace("session_id", std::string{"session-1"});
  parameters.emplace("heartbeat_timeout_ms", heartbeat_timeout_ms);
  return parameters;
}

TEST(RemoteProviderSource, DeliversGatedFramesAndStopsAfterStop) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  auto publisher =
      std::make_shared<rclcpp::Node>("provider_source_publisher");
  auto frame_pub =
      publisher->create_publisher<slam_interfaces::msg::ProviderFrameV1>(
          "/slam_provider/frame_v1", RemoteProviderSource::frameQos());
  auto status_pub = publisher->create_publisher<
      slam_interfaces::msg::ProviderRuntimeStatusV1>(
      "/slam_provider/runtime_status_v1", RemoteProviderSource::statusQos());

  RemoteProviderSource source;
  std::mutex frames_mutex;
  std::vector<LocalMapFrame> frames;
  ASSERT_TRUE(source.setFrameCallback([&](LocalMapFrame delivered) {
                std::lock_guard<std::mutex> lock(frames_mutex);
                frames.push_back(std::move(delivered));
              })
                  .isOk());
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publisher);
  executor.add_node(lifecycle->get_node_base_interface());

  const auto delivered_count = [&]() {
    std::lock_guard<std::mutex> lock(frames_mutex);
    return frames.size();
  };
  // Republish until the receiver matched and processed the message; DDS
  // discovery can race the first publish.
  const auto publish_until = [&](auto publisher_shared, auto message,
                                 auto predicate, auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      publisher_shared->publish(message);
      executor.spin_some();
      if (predicate()) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };

  ASSERT_TRUE(publish_until(status_pub, status(0, "session-1", 1),
                            [&] { return source.metrics().statuses_accepted == 1U; },
                            5s));
  ASSERT_TRUE(publish_until(frame_pub, frame(0, 0, 1'000'000'000),
                            [&] { return delivered_count() == 1U; }, 5s));
  {
    std::lock_guard<std::mutex> lock(frames_mutex);
    ASSERT_EQ(frames.size(), 1U);
    EXPECT_EQ(frames[0].keyframe_id, 0U);
    EXPECT_EQ(frames[0].timestamp_ns, 1'000'000'000);
    EXPECT_EQ(frames[0].odom_frame, "odom");
    EXPECT_EQ(frames[0].base_frame, "base_link");
    EXPECT_EQ(frames[0].cloud_frame, "lidar_link");
  }

  // Frames published after stop must not be delivered.
  ASSERT_TRUE(source.stop().isOk());
  frame_pub->publish(frame(0, 1, 2'000'000'000));
  for (int attempt = 0; attempt < 20; ++attempt) {
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(delivered_count(), 1U);
}

TEST(RemoteProviderSource, InvalidFrameMarksHealthDegradedWithoutDelivery) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  auto publisher =
      std::make_shared<rclcpp::Node>("provider_source_publisher");
  auto frame_pub =
      publisher->create_publisher<slam_interfaces::msg::ProviderFrameV1>(
          "/slam_provider/frame_v1", RemoteProviderSource::frameQos());
  auto status_pub = publisher->create_publisher<
      slam_interfaces::msg::ProviderRuntimeStatusV1>(
      "/slam_provider/runtime_status_v1", RemoteProviderSource::statusQos());

  RemoteProviderSource source;
  std::mutex frames_mutex;
  std::vector<LocalMapFrame> frames;
  ASSERT_TRUE(source.setFrameCallback([&](LocalMapFrame delivered) {
                std::lock_guard<std::mutex> lock(frames_mutex);
                frames.push_back(std::move(delivered));
              })
                  .isOk());
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publisher);
  executor.add_node(lifecycle->get_node_base_interface());
  const auto publish_until = [&](auto publisher_shared, auto message,
                                 auto predicate, auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      publisher_shared->publish(message);
      executor.spin_some();
      if (predicate()) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };

  auto forbidden = frame(0, 0, 1'000'000'000);
  forbidden.odom_frame = "camera_init";
  ASSERT_TRUE(publish_until(status_pub, status(0, "session-1", 1),
                            [&] { return source.metrics().statuses_accepted == 1U; },
                            5s));
  ASSERT_TRUE(publish_until(frame_pub, forbidden,
                            [&] { return source.metrics().frames_rejected == 1U; },
                            5s));
  {
    std::lock_guard<std::mutex> lock(frames_mutex);
    EXPECT_TRUE(frames.empty());
  }
  const ModuleHealth health = source.health();
  EXPECT_EQ(health.state, HealthState::Degraded);
  EXPECT_NE(health.message.find("forbidden"), std::string::npos);
}

TEST(RemoteProviderSource, HeartbeatStaleReflectedInHealth) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  auto publisher =
      std::make_shared<rclcpp::Node>("provider_source_publisher");
  auto status_pub = publisher->create_publisher<
      slam_interfaces::msg::ProviderRuntimeStatusV1>(
      "/slam_provider/runtime_status_v1", RemoteProviderSource::statusQos());

  RemoteProviderSource source;
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters(50)).isOk());
  ASSERT_TRUE(source.start().isOk());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publisher);
  executor.add_node(lifecycle->get_node_base_interface());
  const auto publish_until = [&](auto message, auto predicate, auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      status_pub->publish(message);
      executor.spin_some();
      if (predicate()) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };

  EXPECT_EQ(source.health().state, HealthState::Degraded);
  ASSERT_TRUE(publish_until(status(0, "session-1", 1),
                            [&] { return source.metrics().statuses_accepted == 1U; },
                            5s));
  EXPECT_EQ(source.health().state, HealthState::Healthy);

  std::this_thread::sleep_for(150ms);
  const ModuleHealth stale = source.health();
  EXPECT_EQ(stale.state, HealthState::Degraded);
  EXPECT_NE(stale.message.find("stale"), std::string::npos);

  ASSERT_TRUE(publish_until(status(0, "session-1", 2),
                            [&] { return source.metrics().statuses_accepted == 2U; },
                            5s));
  EXPECT_EQ(source.health().state, HealthState::Healthy);
}

TEST(RemoteProviderSource, OdometryTelemetryIsCounted) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  auto publisher =
      std::make_shared<rclcpp::Node>("provider_source_publisher");
  auto odometry_pub = publisher->create_publisher<nav_msgs::msg::Odometry>(
      "/slam_provider/odometry", RemoteProviderSource::odometryQos());

  RemoteProviderSource source;
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(publisher);
  executor.add_node(lifecycle->get_node_base_interface());
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp(1);
  while (std::chrono::steady_clock::now() < deadline &&
         source.odometryMessages() == 0U) {
    odometry_pub->publish(message);
    executor.spin_some();
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(source.odometryMessages(), 1U);
}

namespace {

// Canonical odometry with the given measurement stamp (ns) and pose.
nav_msgs::msg::Odometry canonicalOdometry(std::int64_t nanoseconds,
                                          double x = 1.0) {
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp(nanoseconds);
  message.header.frame_id = "odom";
  message.child_frame_id = "base_link";
  message.pose.pose.position.x = x;
  message.pose.pose.orientation.w = 1.0;
  return message;
}

}  // namespace

// Drives the source through injectOdometry (the same validation/dispatch
// path as the DDS subscription handler) so the callback contract is verified
// without any in-process pub/sub delivery.
TEST(RemoteProviderSource, OdometryCallbackGetsStrictlyIncreasingOnly) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::vector<std::int64_t> delivered_stamps;
  ASSERT_TRUE(source
                  .setOdometryCallback([&](const nav_msgs::msg::Odometry& message) {
                    std::lock_guard<std::mutex> lock(delivered_mutex);
                    delivered_stamps.push_back(message.header.stamp.sec *
                                                   1'000'000'000LL +
                                               message.header.stamp.nanosec);
                  })
                  .isOk());
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(1'000)).isOk());
  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(2'000)).isOk());
  EXPECT_EQ(source.odometryMessages(), 2U);

  // Equal timestamp is not strictly increasing: rejected, not delivered.
  const Status equal_stamp = source.injectOdometry(canonicalOdometry(2'000));
  EXPECT_EQ(equal_stamp.code, ErrorCode::InvalidData);
  EXPECT_NE(equal_stamp.message.find("strictly increasing"),
            std::string::npos);
  // Older timestamp: rejected, not delivered.
  EXPECT_FALSE(source.injectOdometry(canonicalOdometry(1'500)).isOk());
  EXPECT_EQ(source.odometryMessages(), 4U);

  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_stamps, (std::vector<std::int64_t>{1'000, 2'000}));
  }

  // After stop the source must never dispatch again.
  ASSERT_TRUE(source.stop().isOk());
  EXPECT_EQ(source.injectOdometry(canonicalOdometry(3'000)).code,
            ErrorCode::InvalidState);
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_stamps.size(), 2U);
  }

  // After detach the source must never dispatch either.
  ASSERT_TRUE(source.detachNode().isOk());
  EXPECT_EQ(source.injectOdometry(canonicalOdometry(4'000)).code,
            ErrorCode::InvalidState);
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_stamps.size(), 2U);
  }
}

TEST(RemoteProviderSource, OdometryCallbackWithoutCallbackIsTelemetryOnly) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  RemoteProviderSource source;
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  // No callback installed: legal messages are consumed as telemetry and
  // never dispatch (there is nothing to dispatch to).
  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(1'000)).isOk());
  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(2'000)).isOk());
  EXPECT_EQ(source.odometryMessages(), 2U);
}

TEST(RemoteProviderSource, IllegalOdometryIsRejectedWithoutDispatch) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::size_t delivered = 0;
  ASSERT_TRUE(source
                  .setOdometryCallback([&](const nav_msgs::msg::Odometry&) {
                    std::lock_guard<std::mutex> lock(delivered_mutex);
                    ++delivered;
                  })
                  .isOk());
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  auto zero_stamp = canonicalOdometry(0);
  EXPECT_EQ(source.injectOdometry(zero_stamp).code, ErrorCode::InvalidData);

  auto negative_stamp = canonicalOdometry(1'000);
  negative_stamp.header.stamp.sec = -1;
  EXPECT_EQ(source.injectOdometry(negative_stamp).code,
            ErrorCode::InvalidData);

  auto empty_frames = canonicalOdometry(1'000);
  empty_frames.header.frame_id.clear();
  EXPECT_EQ(source.injectOdometry(empty_frames).code, ErrorCode::InvalidData);

  auto alias_frames = canonicalOdometry(1'000);
  alias_frames.child_frame_id = "body";
  EXPECT_EQ(source.injectOdometry(alias_frames).code, ErrorCode::InvalidData);

  auto same_frames = canonicalOdometry(1'000);
  same_frames.child_frame_id = "odom";
  EXPECT_EQ(source.injectOdometry(same_frames).code, ErrorCode::InvalidData);

  auto nan_position = canonicalOdometry(1'000);
  nan_position.pose.pose.position.y = std::nan("");
  EXPECT_EQ(source.injectOdometry(nan_position).code, ErrorCode::InvalidData);

  auto nan_orientation = canonicalOdometry(1'000);
  nan_orientation.pose.pose.orientation.z = std::nan("");
  EXPECT_EQ(source.injectOdometry(nan_orientation).code,
            ErrorCode::InvalidData);

  auto unnormalized = canonicalOdometry(1'000);
  unnormalized.pose.pose.orientation.x = 1.0;
  const Status unnormalized_status = source.injectOdometry(unnormalized);
  EXPECT_NE(unnormalized_status.message.find("normalized"),
            std::string::npos);

  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered, 0U);
  }
  // A single illegal message must not poison the monotonic watermark.
  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(1'000)).isOk());
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered, 1U);
  }
}

TEST(RemoteProviderSource, ResetSessionClearsOdometryMonotonicWatermark) {
  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::vector<std::int64_t> delivered_stamps;
  ASSERT_TRUE(source
                  .setOdometryCallback([&](const nav_msgs::msg::Odometry& message) {
                    std::lock_guard<std::mutex> lock(delivered_mutex);
                    delivered_stamps.push_back(message.header.stamp.sec *
                                                   1'000'000'000LL +
                                               message.header.stamp.nanosec);
                  })
                  .isOk());
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  ASSERT_TRUE(source.configure(pluginParameters()).isOk());
  ASSERT_TRUE(source.start().isOk());

  ASSERT_TRUE(source.injectOdometry(canonicalOdometry(1'000)).isOk());
  // A new session may legitimately restart at an earlier timestamp.
  ASSERT_TRUE(source.stop().isOk());
  ASSERT_TRUE(source.resetSession().isOk());
  ASSERT_TRUE(source.start().isOk());
  EXPECT_TRUE(source.injectOdometry(canonicalOdometry(500)).isOk());
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_stamps, (std::vector<std::int64_t>{1'000, 500}));
  }
}

TEST(RemoteProviderSource, ManifestMatchesContractSchema) {
  const std::string manifest =
      std::string{ZKYD_SOURCE_DIR} + "/provider_source/plugin_description.yaml";
  auto metadata = zkyd::plugin_loader::parsePluginMetadata(
      manifest, "zkyd::LmrSourcePlugin");
  ASSERT_TRUE(metadata.ok()) << metadata.status.message;
  EXPECT_EQ(metadata.value->classId(), "zkyd_mola/RemoteProviderSource");
  EXPECT_EQ(metadata.value->baseClass(), "zkyd::LmrSourcePlugin");
  EXPECT_EQ(metadata.value->apiVersion(), kPluginApiVersion);
  EXPECT_EQ(metadata.value->capabilities(),
            (std::vector<std::string>{"local_map_frames", "odometry",
                                      "localization_pose", "provider_frame_v1",
                                      "provider_status_v1"}));
  EXPECT_EQ(metadata.value->parameters().size(), 7U);
}

TEST(RemoteProviderSource, LoadsThroughPluginlib) {
  pluginlib::ClassLoader<zkyd::LmrSourcePlugin> loader(
      "slam_ros_api", "zkyd::LmrSourcePlugin");
  const auto classes = loader.getDeclaredClasses();
  EXPECT_NE(std::find(classes.begin(), classes.end(),
                      std::string{"zkyd_mola/RemoteProviderSource"}),
            classes.end());
  auto plugin = loader.createUniqueInstance("zkyd_mola/RemoteProviderSource");
  ASSERT_NE(plugin, nullptr);
  EXPECT_EQ(plugin->apiVersion(), kPluginApiVersion);
}

TEST(RemoteProviderSource, RejectsInvalidLifecycleOrdering) {
  RemoteProviderSource source;
  const ParameterMap parameters = pluginParameters();
  EXPECT_FALSE(source.configure(parameters).isOk());
  EXPECT_FALSE(source.start().isOk());
  EXPECT_FALSE(source.stop().isOk());
  EXPECT_FALSE(source.resetSession().isOk());
  EXPECT_FALSE(source.detachNode().isOk());

  auto lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "provider_source_fixture");
  ASSERT_TRUE(source.attachNode(*lifecycle).isOk());
  EXPECT_FALSE(source.resetSession().isOk());
  ASSERT_TRUE(source.configure(parameters).isOk());
  ASSERT_TRUE(source.resetSession().isOk());
  const Pose3D extrinsic = source.baseToCloud();
  EXPECT_DOUBLE_EQ(extrinsic.q.w(), 1.0);
  EXPECT_DOUBLE_EQ(extrinsic.t.norm(), 0.0);
  ASSERT_TRUE(source.start().isOk());
  EXPECT_FALSE(source.start().isOk());
  EXPECT_FALSE(source.detachNode().isOk());
  ASSERT_TRUE(source.stop().isOk());
  EXPECT_FALSE(source.stop().isOk());
  ASSERT_TRUE(source.detachNode().isOk());
  EXPECT_FALSE(source.health().message.empty());
}

// RAII fixture for localization tests: attaches, configures with the
// standard session-1 provider parameters, starts, and spins. A status
// publisher provides the DDS handshake path so the gate is established the
// same way it is in production. setup() must be asserted ok by the caller
// (gtest ASSERT macros are invalid in a constructor).
class LocalizationSourceFixture {
 public:
  LocalizationSourceFixture(RemoteProviderSource& source,
                            const std::string& tag)
      : source_(source) {
    lifecycle = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        "provider_source_localization_fixture_" + tag);
    publisher = std::make_shared<rclcpp::Node>(
        "provider_source_localization_pub_" + tag);
    status_pub = publisher->create_publisher<
        slam_interfaces::msg::ProviderRuntimeStatusV1>(
        "/slam_provider/runtime_status_v1", RemoteProviderSource::statusQos());
  }

  Status setup() {
    if (Status status = source_.attachNode(*lifecycle); !status.isOk()) {
      return status;
    }
    if (Status status = source_.configure(pluginParameters()); !status.isOk()) {
      return status;
    }
    if (Status status = source_.start(); !status.isOk()) {
      return status;
    }
    executor.add_node(publisher);
    executor.add_node(lifecycle->get_node_base_interface());
    return Status::okStatus();
  }

  // Publishes status messages on the DDS topic until the gate has accepted
  // the given count.
  bool handshake(const slam_interfaces::msg::ProviderRuntimeStatusV1& message,
                 std::uint64_t expected_accepted = 1U) {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      status_pub->publish(message);
      executor.spin_some();
      if (source_.metrics().statuses_accepted >= expected_accepted) return true;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  RemoteProviderSource& source_;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> lifecycle;
  std::shared_ptr<rclcpp::Node> publisher;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<slam_interfaces::msg::ProviderRuntimeStatusV1>::SharedPtr
      status_pub;
};

TEST(RemoteProviderSource, LocalizationPoseIsHandedToCallbackAndCounted) {
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::vector<std::uint64_t> delivered_sequences;
  ASSERT_TRUE(
      source
          .setLocalizationCallback(
              [&](const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
                std::lock_guard<std::mutex> lock(delivered_mutex);
                delivered_sequences.push_back(message.localization_sequence);
              })
          .isOk());
  LocalizationSourceFixture fixture(source, "dispatch");
  ASSERT_TRUE(fixture.setup().isOk());

  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(1, 0, "session-1")).isOk());
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(2, 0, "session-1")).isOk());
  EXPECT_EQ(source.localizationMessages(), 2U);
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_sequences, (std::vector<std::uint64_t>{1, 2}));
  }
  // The gate rejects poses only on handshake failures; identity of delivered
  // poses is verified through the callback, and the source reports healthy.
  EXPECT_EQ(source.health().state, HealthState::Healthy);
}

TEST(RemoteProviderSource, LocalizationTelemetryIsCountedWithoutCallback) {
  RemoteProviderSource source;
  LocalizationSourceFixture fixture(source, "telemetry");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  // No callback installed: legal poses are consumed as telemetry and there is
  // nothing to dispatch to; poses still count.
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(1, 0, "session-1")).isOk());
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(2, 0, "session-1")).isOk());
  EXPECT_EQ(source.localizationMessages(), 2U);
}

TEST(RemoteProviderSource, LocalizationRejectsAliasFrames) {
  RemoteProviderSource source;
  std::atomic<std::size_t> delivered{0};
  ASSERT_TRUE(source
                  .setLocalizationCallback(
                      [&](const slam_interfaces::msg::ProviderLocalizationPoseV1&) {
                        delivered.fetch_add(1, std::memory_order_relaxed);
                      })
                  .isOk());
  LocalizationSourceFixture fixture(source, "alias_frames");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  auto alias_map = localizationPose(1, 0, "session-1");
  alias_map.map_frame = "camera_init";
  auto alias_map_status = source.injectLocalizationPose(alias_map);
  EXPECT_EQ(alias_map_status.code, ErrorCode::InvalidData);
  EXPECT_NE(alias_map_status.message.find("alias"), std::string::npos);

  auto alias_odom = localizationPose(2, 0, "session-1");
  alias_odom.odom_frame = "body";
  EXPECT_EQ(source.injectLocalizationPose(alias_odom).code, ErrorCode::InvalidData);

  auto alias_base = localizationPose(3, 0, "session-1");
  alias_base.base_frame = "body";
  EXPECT_EQ(source.injectLocalizationPose(alias_base).code, ErrorCode::InvalidData);

  auto duplicate_frames = localizationPose(4, 0, "session-1");
  duplicate_frames.base_frame = duplicate_frames.odom_frame;
  auto duplicate_status = source.injectLocalizationPose(duplicate_frames);
  EXPECT_EQ(duplicate_status.code, ErrorCode::InvalidData);
  EXPECT_NE(duplicate_status.message.find("distinct"), std::string::npos);

  EXPECT_EQ(source.localizationMessages(), 4U);
  EXPECT_EQ(delivered.load(), 0U);
}

TEST(RemoteProviderSource, LocalizationRejectsIllegalStampsAndPoses) {
  RemoteProviderSource source;
  std::atomic<std::size_t> delivered{0};
  ASSERT_TRUE(source
                  .setLocalizationCallback(
                      [&](const slam_interfaces::msg::ProviderLocalizationPoseV1&) {
                        delivered.fetch_add(1, std::memory_order_relaxed);
                      })
                  .isOk());
  LocalizationSourceFixture fixture(source, "illegal");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  auto zero_stamp = localizationPose(1, 0, "session-1");
  zero_stamp.measurement_stamp = stamp(0);
  EXPECT_EQ(source.injectLocalizationPose(zero_stamp).code, ErrorCode::InvalidData);

  auto negative_stamp = localizationPose(2, 0, "session-1");
  negative_stamp.measurement_stamp.sec = -1;
  EXPECT_EQ(source.injectLocalizationPose(negative_stamp).code,
            ErrorCode::InvalidData);

  auto nan_map_position = localizationPose(3, 0, "session-1");
  nan_map_position.map_pose.pose.position.z = std::nan("");
  auto nan_position_status = source.injectLocalizationPose(nan_map_position);
  EXPECT_EQ(nan_position_status.code, ErrorCode::InvalidData);
  EXPECT_NE(nan_position_status.message.find("finite"), std::string::npos);

  auto nan_odom_orientation = localizationPose(4, 0, "session-1");
  nan_odom_orientation.odom_pose.pose.orientation.w = std::nan("");
  auto nan_orientation_status = source.injectLocalizationPose(nan_odom_orientation);
  EXPECT_EQ(nan_orientation_status.code, ErrorCode::InvalidData);
  EXPECT_NE(nan_orientation_status.message.find("finite"), std::string::npos);

  auto unnormalized = localizationPose(5, 0, "session-1");
  unnormalized.map_pose.pose.orientation.x = 1.0;
  unnormalized.map_pose.pose.orientation.w = 1.0;
  auto unnormalized_status = source.injectLocalizationPose(unnormalized);
  EXPECT_EQ(unnormalized_status.code, ErrorCode::InvalidData);
  EXPECT_NE(unnormalized_status.message.find("normalized"), std::string::npos);

  auto nan_covariance = localizationPose(6, 0, "session-1");
  nan_covariance.odom_pose.covariance[24] = std::nan("");
  auto nan_covariance_status = source.injectLocalizationPose(nan_covariance);
  EXPECT_EQ(nan_covariance_status.code, ErrorCode::InvalidData);
  EXPECT_NE(nan_covariance_status.message.find("covariance"), std::string::npos);

  EXPECT_EQ(source.localizationMessages(), 6U);
  EXPECT_EQ(delivered.load(), 0U);
  // An illegal sequence must not poison the watermark: a valid pose after all
  // rejections is still dispatched (sequence 7 was not accepted above).
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(7, 0, "session-1")).isOk());
  EXPECT_EQ(delivered.load(), 1U);
}

TEST(RemoteProviderSource, LocalizationSequenceMustBeStrictlyIncreasing) {
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::vector<std::uint64_t> delivered_sequences;
  ASSERT_TRUE(
      source
          .setLocalizationCallback(
              [&](const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
                std::lock_guard<std::mutex> lock(delivered_mutex);
                delivered_sequences.push_back(message.localization_sequence);
              })
          .isOk());
  LocalizationSourceFixture fixture(source, "sequence");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  // Arbitrary first sequence is accepted (no watermark yet).
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(100, 0, "session-1")).isOk());
  // Strictly greater sequence accepted (a gap is fine: sequence is a monotonic
  // index, not a contiguity contract).
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(102, 0, "session-1")).isOk());
  // Equal to the watermark: rejected.
  auto duplicate = source.injectLocalizationPose(localizationPose(102, 0, "session-1"));
  EXPECT_EQ(duplicate.code, ErrorCode::InvalidData);
  EXPECT_NE(duplicate.message.find("strictly increasing"), std::string::npos);
  // Older than the watermark: rejected.
  EXPECT_EQ(source.injectLocalizationPose(localizationPose(101, 0, "session-1")).code,
            ErrorCode::InvalidData);
  EXPECT_EQ(source.localizationMessages(), 4U);
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_sequences, (std::vector<std::uint64_t>{100, 102}));
  }
}

TEST(RemoteProviderSource, LocalizationResetClearsSequenceWatermark) {
  RemoteProviderSource source;
  std::mutex delivered_mutex;
  std::vector<std::uint64_t> delivered_sequences;
  ASSERT_TRUE(
      source
          .setLocalizationCallback(
              [&](const slam_interfaces::msg::ProviderLocalizationPoseV1& message) {
                std::lock_guard<std::mutex> lock(delivered_mutex);
                delivered_sequences.push_back(message.localization_sequence);
              })
          .isOk());
  LocalizationSourceFixture fixture(source, "reset_watermark");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  ASSERT_TRUE(source.injectLocalizationPose(localizationPose(5, 0, "session-1")).isOk());
  // A new session may legitimately restart its sequence at a lower value; the
  // independent localization watermark must be cleared by resetSession.
  ASSERT_TRUE(source.stop().isOk());
  ASSERT_TRUE(source.resetSession().isOk());
  ASSERT_TRUE(source.start().isOk());
  // Re-establish the handshake after the reset cleared the gate. The fixture
  // still owns the status publisher and executor, which remain usable while
  // the source's subscriptions are re-created by start().
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(1, 0, "session-1")).isOk());
  {
    std::lock_guard<std::mutex> lock(delivered_mutex);
    EXPECT_EQ(delivered_sequences, (std::vector<std::uint64_t>{5, 1}));
  }
}

TEST(RemoteProviderSource, LocalizationRejectsBeforeHandshake) {
  RemoteProviderSource source;
  std::atomic<std::size_t> delivered{0};
  ASSERT_TRUE(source
                  .setLocalizationCallback(
                      [&](const slam_interfaces::msg::ProviderLocalizationPoseV1&) {
                        delivered.fetch_add(1, std::memory_order_relaxed);
                      })
                  .isOk());
  // No status handshake is published: the gate is configured but not
  // established, so the pose must be rejected as InvalidData.
  LocalizationSourceFixture fixture(source, "no_handshake");
  ASSERT_TRUE(fixture.setup().isOk());
  auto result = source.injectLocalizationPose(localizationPose(1, 0, "session-1"));
  EXPECT_EQ(result.code, ErrorCode::InvalidData);
  EXPECT_NE(result.message.find("handshake"), std::string::npos);
  EXPECT_EQ(source.localizationMessages(), 1U);
  EXPECT_EQ(delivered.load(), 0U);
}

TEST(RemoteProviderSource, LocalizationRejectsSessionMismatchAndStaleRevision) {
  RemoteProviderSource source;
  std::atomic<std::size_t> delivered{0};
  ASSERT_TRUE(source
                  .setLocalizationCallback(
                      [&](const slam_interfaces::msg::ProviderLocalizationPoseV1&) {
                        delivered.fetch_add(1, std::memory_order_relaxed);
                      })
                  .isOk());
  LocalizationSourceFixture fixture(source, "session");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(2, "session-1", 1)));

  auto other_session = localizationPose(1, 2, "session-2");
  auto session_status = source.injectLocalizationPose(other_session);
  EXPECT_EQ(session_status.code, ErrorCode::InvalidData);
  EXPECT_NE(session_status.message.find("session"), std::string::npos);

  // Handshaked revision is 2; a lower-revision pose is stale.
  auto stale = localizationPose(2, 1, "session-1");
  auto stale_status = source.injectLocalizationPose(stale);
  EXPECT_EQ(stale_status.code, ErrorCode::InvalidData);
  EXPECT_NE(stale_status.message.find("stale"), std::string::npos);

  // A matching pose is accepted at the handshaked revision.
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(3, 2, "session-1")).isOk());
  EXPECT_EQ(delivered.load(), 1U);
  EXPECT_EQ(source.localizationMessages(), 3U);
}

TEST(RemoteProviderSource, LocalizationRejectsHigherRevisionUntilHandshake) {
  RemoteProviderSource source;
  std::atomic<std::size_t> delivered{0};
  ASSERT_TRUE(source
                  .setLocalizationCallback(
                      [&](const slam_interfaces::msg::ProviderLocalizationPoseV1&) {
                        delivered.fetch_add(1, std::memory_order_relaxed);
                      })
                  .isOk());
  LocalizationSourceFixture fixture(source, "higher_revision");
  ASSERT_TRUE(fixture.setup().isOk());
  ASSERT_TRUE(fixture.handshake(status(0, "session-1", 1)));

  // Pose carries a higher revision than the handshake, without a status
  // handshake for it: rejected, matching the frame_v1 protocol-error rule.
  auto higher = source.injectLocalizationPose(localizationPose(1, 1, "session-1"));
  EXPECT_EQ(higher.code, ErrorCode::InvalidData);
  EXPECT_NE(higher.message.find("exceeds"), std::string::npos);

  // A status handshake for the newer revision allows poses at that revision,
  // and re-baselines the sequence watermark.
  ASSERT_TRUE(fixture.handshake(status(1, "session-1", 2), 2U));
  EXPECT_TRUE(source.injectLocalizationPose(localizationPose(1, 1, "session-1")).isOk());
  EXPECT_EQ(delivered.load(), 1U);
}

}  // namespace

