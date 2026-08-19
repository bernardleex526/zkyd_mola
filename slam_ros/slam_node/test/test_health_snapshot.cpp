#include <gtest/gtest.h>

#include <lifecycle_msgs/msg/state.hpp>
#include <string>

#include "zkyd_mola/slam_node/health_snapshot.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::slam_node;

constexpr std::uint8_t kActive = lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
constexpr std::uint8_t kInactive =
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
constexpr std::uint8_t kUnconfigured =
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED;
constexpr std::uint8_t kFinalized =
    lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED;

HealthSnapshotInput activeHealthyInput() {
  HealthSnapshotInput input;
  input.lifecycle_state = kActive;
  input.tf_available = true;
  return input;
}

TEST(HealthSnapshot, UnconfiguredIsDegradedWithLifecycleMessage) {
  HealthSnapshotInput input;
  input.lifecycle_state = kUnconfigured;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 1U);
  EXPECT_NE(health.message.find("unconfigured"), std::string::npos);
}

TEST(HealthSnapshot, InactiveIsDegradedWithLifecycleMessage) {
  HealthSnapshotInput input;
  input.lifecycle_state = kInactive;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 1U);
  EXPECT_NE(health.message.find("inactive"), std::string::npos);
}

TEST(HealthSnapshot, FinalizedIsErrorRegardlessOfPlugins) {
  HealthSnapshotInput input;
  input.lifecycle_state = kFinalized;
  input.source_health.state = HealthState::Healthy;
  input.tf_available = true;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 2U);
  EXPECT_NE(health.message.find("finalized"), std::string::npos);
}

TEST(HealthSnapshot, ActiveHealthyOnlyWhenAllInputsHealthy) {
  const HealthSnapshot health =
      computeHealthSnapshot(activeHealthyInput());
  EXPECT_EQ(health.state, 0U);
  EXPECT_EQ(health.message, "SLAM is healthy");
}

TEST(HealthSnapshot, ActiveWithoutTfIsDegradedWithTfMessage) {
  HealthSnapshotInput input = activeHealthyInput();
  input.tf_available = false;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 1U);
  EXPECT_NE(health.message.find("TF"), std::string::npos);
}

TEST(HealthSnapshot, ActiveDegradedFromSourceHealth) {
  HealthSnapshotInput input = activeHealthyInput();
  input.source_health.state = HealthState::Degraded;
  input.source_health.message = "provider degraded";
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 1U);
  EXPECT_EQ(health.message, "SLAM is degraded");
}

TEST(HealthSnapshot, ActiveErrorFromEnginePluginHealth) {
  HealthSnapshotInput input = activeHealthyInput();
  input.engine_metrics.backend_health = HealthState::Error;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 2U);
  EXPECT_EQ(health.message, "SLAM has an error");
}

TEST(HealthSnapshot, WorstHealthWinsAcrossSourceAndEngine) {
  HealthSnapshotInput input = activeHealthyInput();
  input.source_health.state = HealthState::Error;
  input.engine_metrics.detector_health = HealthState::Degraded;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 2U);
}

TEST(HealthSnapshot, EngineLastErrorMessageIsReportedVerbatim) {
  HealthSnapshotInput input = activeHealthyInput();
  input.engine_metrics.last_error =
      Status::error(ErrorCode::InternalError, "engine", "optimize",
                    "gtsam factorization failed");
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_GE(health.state, 1U);
  EXPECT_NE(health.message.find("gtsam factorization failed"),
            std::string::npos);
}

TEST(HealthSnapshot, DegradedRankPrefersTfMessageOverGenericDegraded) {
  HealthSnapshotInput input = activeHealthyInput();
  input.source_health.state = HealthState::Degraded;
  input.tf_available = false;
  const HealthSnapshot health = computeHealthSnapshot(input);
  EXPECT_EQ(health.state, 1U);
  // The TF gap is the more actionable cause for a degraded-but-not-errored
  // runtime, so it is named in the message (same wording as before the
  // snapshot unification).
  EXPECT_NE(health.message.find("TF"), std::string::npos);
}

}  // namespace
