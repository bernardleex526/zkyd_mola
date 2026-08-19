#include <gtest/gtest.h>

#include <tf2_msgs/msg/tf_message.hpp>

#include <chrono>
#include <cstdint>
#include <lifecycle_msgs/msg/state.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/msg/provider_frame_v1.hpp>
#include <slam_interfaces/msg/provider_runtime_status_v1.hpp>
#include <slam_interfaces/srv/get_provider_info.hpp>
#include <slam_interfaces/srv/reset_provider_session.hpp>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "test_support.hpp"
#include "zkyd_mola/fastlio2_adapter/fastlio2_provider_node.hpp"

namespace {

using namespace std::chrono_literals;
using namespace zkyd;
using namespace zkyd::fastlio2_adapter;
using namespace zkyd::fastlio2_adapter::test;

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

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

LocalMapFrame canonicalFrame() {
  LocalMapFrame frame;
  frame.keyframe_id = 7;
  frame.timestamp_ns = 1'500'000'000;
  frame.odom_frame = "odom";
  frame.base_frame = "base_link";
  frame.cloud_frame = "lidar_link";
  frame.T_odom_base.t = Eigen::Vector3d(1.0, 2.0, 3.0);
  frame.T_odom_base.q = Eigen::Quaterniond::Identity();
  // Core covariance order [Rx Ry Rz Tx Ty Tz]: diagonal 4 5 6 1 2 3.
  for (std::size_t index = 0; index < 6; ++index) {
    frame.odom_covariance(static_cast<Eigen::Index>(index),
                          static_cast<Eigen::Index>(index)) =
        index < 3 ? static_cast<double>(index + 4)
                  : static_cast<double>(index - 2);
  }
  frame.local_cloud.points = {{1.0F, 2.0F, 3.0F, 4.0F},
                              {5.0F, 6.0F, 7.0F, 8.0F}};
  frame.quality = 0.9;
  return frame;
}

TEST(MakeProviderFrameV1, ConvertsCanonicalFrameWithoutPrivateFrames) {
  const auto converted =
      makeProviderFrameV1(canonicalFrame(), "p-id", "p-instance", "s-1", 3, 42,
                          kProviderContractMinor);
  ASSERT_TRUE(converted.ok()) << converted.status.message;
  const auto& message = *converted.value;
  EXPECT_EQ(message.contract_minor, kProviderContractMinor);
  EXPECT_EQ(message.provider_id, "p-id");
  EXPECT_EQ(message.provider_instance, "p-instance");
  EXPECT_EQ(message.session_id, "s-1");
  EXPECT_EQ(message.stream_revision, 3U);
  EXPECT_EQ(message.frame_sequence, 42U);
  EXPECT_EQ(message.measurement_stamp.sec, 1);
  EXPECT_EQ(message.measurement_stamp.nanosec, 500'000'000U);
  EXPECT_EQ(message.odom_frame, "odom");
  EXPECT_EQ(message.base_frame, "base_link");
  EXPECT_EQ(message.local_cloud.header.frame_id, "lidar_link");
  // Cloud stamp equals the measurement stamp.
  EXPECT_EQ(message.local_cloud.header.stamp.sec,
            message.measurement_stamp.sec);
  EXPECT_EQ(message.local_cloud.header.stamp.nanosec,
            message.measurement_stamp.nanosec);
  EXPECT_DOUBLE_EQ(message.odom_pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(message.odom_pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(message.odom_pose.pose.position.z, 3.0);
  // Reverse permutation: core diagonal 4 5 6 1 2 3 becomes the ROS
  // diagonal 1 2 3 4 5 6 again.
  for (std::size_t index = 0; index < 6; ++index) {
    EXPECT_DOUBLE_EQ(message.odom_pose.covariance[index * 6 + index],
                     static_cast<double>(index + 1));
  }
  ASSERT_EQ(message.local_cloud.width, 2U);
  ASSERT_EQ(message.local_cloud.fields.size(), 4U);
  EXPECT_FLOAT_EQ(message.quality, 0.9F);
}

TEST(MakeProviderFrameV1, RejectsNonCanonicalFrames) {
  auto private_odom = canonicalFrame();
  private_odom.odom_frame = "camera_init";
  EXPECT_FALSE(makeProviderFrameV1(private_odom, "p", "i", "s", 1, 0, 0).ok());

  auto private_base = canonicalFrame();
  private_base.base_frame = "body";
  EXPECT_FALSE(makeProviderFrameV1(private_base, "p", "i", "s", 1, 0, 0).ok());

  auto private_cloud = canonicalFrame();
  private_cloud.cloud_frame = "camera_init";
  EXPECT_FALSE(makeProviderFrameV1(private_cloud, "p", "i", "s", 1, 0, 0).ok());

  auto empty_cloud_frame = canonicalFrame();
  empty_cloud_frame.cloud_frame.clear();
  EXPECT_FALSE(
      makeProviderFrameV1(empty_cloud_frame, "p", "i", "s", 1, 0, 0).ok());

  auto same_frames = canonicalFrame();
  same_frames.base_frame = same_frames.odom_frame;
  EXPECT_FALSE(makeProviderFrameV1(same_frames, "p", "i", "s", 1, 0, 0).ok());

  auto bad_stamp = canonicalFrame();
  bad_stamp.timestamp_ns = 0;
  EXPECT_FALSE(makeProviderFrameV1(bad_stamp, "p", "i", "s", 1, 0, 0).ok());
}

TEST(GenerateUuidV4, ProducesRfc4122StyleRandomIdentifiers) {
  const std::string first = generateUuidV4();
  const std::string second = generateUuidV4();
  EXPECT_EQ(first.size(), 36U);
  EXPECT_EQ(first[8], '-');
  EXPECT_EQ(first[13], '-');
  EXPECT_EQ(first[18], '-');
  EXPECT_EQ(first[23], '-');
  EXPECT_EQ(first[14], '4');  // version 4
  EXPECT_NE(std::string("89ab").find(first[19]), std::string::npos);
  EXPECT_NE(first, second);
}

TEST(KeyframeOutputQueue, OverflowsDroppingOldestWithoutReusingSequences) {
  KeyframeOutputQueue queue(2);
  LocalMapFrame base = canonicalFrame();

  std::uint64_t first = 0;
  EXPECT_TRUE(queue.push(base, "s", 1, first));
  std::uint64_t second = 0;
  EXPECT_TRUE(queue.push(base, "s", 1, second));
  std::uint64_t third = 0;
  EXPECT_FALSE(queue.push(base, "s", 1, third));  // dropped oldest
  EXPECT_EQ(first, 0U);
  EXPECT_EQ(second, 1U);
  EXPECT_EQ(third, 2U);  // sequence is never reused
  EXPECT_EQ(queue.overflow_count(), 1U);

  auto item = queue.pop();
  ASSERT_TRUE(item.has_value());
  EXPECT_EQ(item->frame_sequence, 1U);  // sequence 0 was dropped
  item = queue.pop();
  ASSERT_TRUE(item.has_value());
  EXPECT_EQ(item->frame_sequence, 2U);

  std::uint64_t fourth = 0;
  EXPECT_TRUE(queue.push(base, "s", 1, fourth));
  EXPECT_EQ(fourth, 3U);

  queue.shutdown();
  item = queue.pop();
  ASSERT_TRUE(item.has_value());
  EXPECT_EQ(item->frame_sequence, 3U);
  EXPECT_FALSE(queue.pop().has_value());  // drained after shutdown
}

rclcpp::NodeOptions providerOptions() {
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.arguments({"--ros-args", "-r", "__ns:=/slam/providers/fastlio2"});
  options.parameter_overrides({
      rclcpp::Parameter("input.odometry_topic", "/test_fastlio2/odom"),
      rclcpp::Parameter("input.local_cloud_topic", "/test_fastlio2/cloud"),
      rclcpp::Parameter("pipeline.keyframe_distance_m", 0.000001),
      rclcpp::Parameter("output.queue_capacity", 2),
  });
  return options;
}

TEST(FastLio2Provider, LifecycleGatesDeliveryAndOutputsCanonicalData) {
  auto node = std::make_shared<FastLio2ProviderNode>(providerOptions());
  auto publisher = std::make_shared<rclcpp::Node>("fastlio2_provider_input");
  auto odom_pub = publisher->create_publisher<nav_msgs::msg::Odometry>(
      "/test_fastlio2/odom", FastLio2Adapter::odometryQos());
  auto cloud_pub = publisher->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/test_fastlio2/cloud", FastLio2Adapter::cloudQos());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(publisher);

  const auto spin_for = [&](std::chrono::milliseconds duration) {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  };
  const auto publish_until = [&](auto odom_message, auto cloud_message,
                                 auto predicate, auto timeout) {
    // Every iteration uses a fresh timestamp so the pipeline never sees
    // duplicate stamps (which it correctly treats as invalid input).
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::int64_t iteration = 0;
    while (std::chrono::steady_clock::now() < deadline) {
      odom_pub->publish(
          odometry(odom_message + iteration * 1'000'000, 0.0));
      cloud_pub->publish(
          cloud(cloud_message + iteration * 1'000'000));
      executor.spin_some();
      if (predicate()) return true;
      ++iteration;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  // INACTIVE: input is ignored and nothing is published. Checked through the
  // provider's own metrics so the assertion does not depend on DDS delivery.
  odom_pub->publish(odometry(1'000'000'000, 0.0));
  cloud_pub->publish(cloud(1'000'000'000));
  spin_for(100ms);
  EXPECT_EQ(node->metrics().frames_published, 0U);
  EXPECT_EQ(node->metrics().odometry_published, 0U);

  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  // ACTIVE: a synchronized odometry+cloud pair becomes a canonical frame and
  // canonical odometry. Wire-level delivery of the V1 frame/odometry/status
  // messages is covered by the launch-level tests; the unit test verifies
  // the provider's own observable state, which does not depend on DDS.
  ASSERT_TRUE(publish_until(
      2'000'000'000, 2'000'000'000,
      [&] {
        return node->metrics().odometry_published >= 1U &&
               node->metrics().frames_published >= 1U;
      },
      5s));
  {
    const ProviderMetrics metrics = node->metrics();
    EXPECT_GE(metrics.odometry_published, 1U);
    EXPECT_GE(metrics.frames_published, 1U);
    EXPECT_EQ(metrics.conversion_failures, 0U);
    const ModuleHealth health = node->health();
    EXPECT_EQ(health.state, HealthState::Healthy);
  }

  // The provider never broadcasts TF.
  bool publishes_tf = false;
  for (const auto& entry : node->get_topic_names_and_types()) {
    if (entry.first == "/tf") publishes_tf = true;
  }
  EXPECT_FALSE(publishes_tf);

  // DEACTIVATE: input delivery stops and no further outputs are produced.
  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  const auto odometry_before = node->metrics().odometry_published;
  const auto frames_before = node->metrics().frames_published;
  odom_pub->publish(odometry(3'000'000'000, 2.0));
  cloud_pub->publish(cloud(3'000'000'000));
  spin_for(150ms);
  EXPECT_EQ(node->metrics().odometry_published, odometry_before);
  EXPECT_EQ(node->metrics().frames_published, frames_before);

  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
}

TEST(FastLio2Provider, ProviderInfoReportsHonestCapabilities) {
  auto node = std::make_shared<FastLio2ProviderNode>(providerOptions());
  auto observer = std::make_shared<rclcpp::Node>("fastlio2_provider_observer");
  auto client = observer->create_client<slam_interfaces::srv::GetProviderInfo>(
      "/slam/providers/fastlio2/provider_info");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(observer);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  ASSERT_TRUE(client->wait_for_service(5s));

  const auto query = [&]() {
    auto future = client->async_send_request(
        std::make_shared<slam_interfaces::srv::GetProviderInfo::Request>());
    executor.spin_until_future_complete(future, 5s);
    return future.get();
  };

  auto response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->info.contract_major, kProviderContractMajor);
  EXPECT_EQ(response->info.contract_minor, kProviderContractMinor);
  EXPECT_EQ(response->info.provider_id, "zkyd_mola_fastlio2");
  EXPECT_EQ(response->info.provider_major, 1U);
  EXPECT_EQ(response->info.provider_minor, 0U);
  EXPECT_EQ(response->info.mode,
            slam_interfaces::msg::ProviderInfo::MODE_MAPPING);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
  EXPECT_NE(response->info.health_message.find("inactive"),
            std::string::npos);
  EXPECT_EQ(response->info.capabilities,
            (std::vector<std::string>{"health", "odometry", "pose",
                                      "provider_frame_v1"}));
  for (const std::string& capability : response->info.capabilities) {
    for (const char* false_claim :
         {"map_output", "save_map", "load_map", "localization_pose"}) {
      EXPECT_NE(capability, false_claim);
    }
  }

  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_HEALTHY);

  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST(FastLio2Provider, ResetSessionOnlyWhenInactive) {
  auto node = std::make_shared<FastLio2ProviderNode>(providerOptions());
  auto observer = std::make_shared<rclcpp::Node>("fastlio2_provider_observer");
  auto client = observer->create_client<slam_interfaces::srv::ResetProviderSession>(
      "/slam/providers/fastlio2/reset_session");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(observer);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  ASSERT_TRUE(client->wait_for_service(5s));

  const auto reset = [&](const std::string& requested) {
    auto request =
        std::make_shared<slam_interfaces::srv::ResetProviderSession::Request>();
    request->requested_session_id = requested;
    auto future = client->async_send_request(request);
    executor.spin_until_future_complete(future, 5s);
    return future.get();
  };

  auto response = reset("");
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->session_id.size(), 36U);
  EXPECT_EQ(response->stream_revision, 2U);  // initial revision was 1

  response = reset("my-session");
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->session_id, "my-session");
  EXPECT_EQ(response->stream_revision, 3U);

  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  response = reset("");
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_NE(response->error_message.find("inactive"), std::string::npos);

  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  response = reset("");
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->stream_revision, 4U);
  EXPECT_NE(response->session_id, "my-session");

  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST(FastLio2Provider, StatusReflectsHealthAndCountersWithRecovery) {
  auto node = std::make_shared<FastLio2ProviderNode>(providerOptions());
  auto publisher = std::make_shared<rclcpp::Node>("fastlio2_provider_input");
  auto odom_pub = publisher->create_publisher<nav_msgs::msg::Odometry>(
      "/test_fastlio2/odom", FastLio2Adapter::odometryQos());
  auto cloud_pub = publisher->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/test_fastlio2/cloud", FastLio2Adapter::cloudQos());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(publisher);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  // Health and counters are verified through the provider's own observable
  // state; the status message itself is covered by the launch-level tests.
  const auto publish_invalid_until = [&](auto message, auto predicate,
                                         auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::int64_t iteration = 0;
    while (std::chrono::steady_clock::now() < deadline) {
      cloud_pub->publish(
          cloud(message + iteration * 1'000'000, 1.0F, "bogus_frame"));
      executor.spin_some();
      if (predicate()) return true;
      ++iteration;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };
  const auto publish_pair_until = [&](auto odom_message, auto cloud_message,
                                      auto predicate, auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::int64_t iteration = 0;
    while (std::chrono::steady_clock::now() < deadline) {
      odom_pub->publish(
          odometry(odom_message + iteration * 1'000'000, 0.0));
      cloud_pub->publish(
          cloud(cloud_message + iteration * 1'000'000));
      executor.spin_some();
      if (predicate()) return true;
      ++iteration;
      std::this_thread::sleep_for(1ms);
    }
    return false;
  };

  const auto healthy = [&]() {
    return node->health().state == HealthState::Healthy &&
           node->metrics().frames_published >= 1U;
  };
  ASSERT_TRUE(publish_pair_until(2'000'000'000, 2'000'000'000, healthy, 5s));

  // Invalid input degrades the provider and the rejection is counted.
  const auto degraded = [&]() {
    return node->health().state == HealthState::Degraded &&
           node->metrics().invalid_inputs >= 1U;
  };
  ASSERT_TRUE(publish_invalid_until(4'000'000'000, degraded, 5s));

  // A subsequent valid pair recovers the health.
  const auto recovered = [&]() {
    return node->health().state == HealthState::Healthy;
  };
  ASSERT_TRUE(publish_pair_until(5'000'000'000, 5'000'000'000, recovered,
                                 5s));

  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

}  // namespace
