#include <gtest/gtest.h>

#include <cstdint>
#include <lifecycle_msgs/msg/state.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <string>
#include <vector>

#include "zkyd_mola/slam_node/slam_lifecycle_node.hpp"
#include "zkyd_mola/test_plugins/observability.hpp"

namespace {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

void addPluginParameters(std::vector<rclcpp::Parameter>& parameters,
                         const std::string& role, const std::string& name,
                         const std::string& class_id,
                         const std::string& manifest,
                         const std::string& capability) {
  const std::string prefix = "plugins." + role;
  parameters.emplace_back(prefix + ".name", name);
  parameters.emplace_back(prefix + ".type", class_id);
  parameters.emplace_back(prefix + ".manifest", manifest);
  parameters.emplace_back(prefix + ".required_capabilities",
                          std::vector<std::string>{capability});
}

rclcpp::NodeOptions validOptions() {
  const std::string metadata =
      std::string{ZKYD_SOURCE_DIR} + "/system_tests/test_plugins/metadata/";
  std::vector<rclcpp::Parameter> parameters;
  addPluginParameters(parameters, "source", "source",
                      "zkyd_mola_test/TestSource", metadata + "source.yaml",
                      "local_map_frames");
  addPluginParameters(parameters, "detector", "detector",
                      "zkyd_mola_test/TestDetector", metadata + "detector.yaml",
                      "loop_candidates");
  addPluginParameters(parameters, "registration", "registration",
                      "zkyd_mola_test/TestRegistration",
                      metadata + "registration.yaml", "registration");
  addPluginParameters(parameters, "backend", "backend",
                      "zkyd_mola_test/TestBackend", metadata + "backend.yaml",
                      "pose_graph");
  addPluginParameters(parameters, "global_map", "global_map",
                      "zkyd_mola_test/TestGlobalMap",
                      metadata + "global_map.yaml", "global_map");
  addPluginParameters(parameters, "projection", "projection",
                      "zkyd_mola_test/TestProjection",
                      metadata + "projection.yaml", "occupancy");
  parameters.emplace_back("plugins.detector.params.marker", std::int64_t{11});

  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  options.automatically_declare_parameters_from_overrides(true);
  return options;
}

class SlamLifecycleNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) rclcpp::shutdown();
  }

  void SetUp() override {
    ASSERT_EQ(zkyd::test_plugins::livePluginCount(), 0);
    zkyd::test_plugins::resetLifecycleEvents();
  }
};

TEST_F(SlamLifecycleNodeTest,
       OrdersSourceAroundEngineAndReleasesLoadersOnCleanup) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  CallbackReturn callback_return = CallbackReturn::ERROR;

  const auto& inactive = node->configure(callback_return);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(inactive.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(zkyd::test_plugins::lifecycleEvents(),
            (std::vector<std::string>{
                "source.configure", "detector.configure",
                "registration.configure", "backend.configure",
                "global_map.configure", "projection.configure"}));
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 6);

  zkyd::test_plugins::resetLifecycleEvents();
  const auto& active = node->activate(callback_return);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(active.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(zkyd::test_plugins::lifecycleEvents(),
            (std::vector<std::string>{
                "source.reset", "detector.reset", "registration.reset",
                "backend.reset", "global_map.reset", "projection.reset",
                "detector.start", "registration.start", "backend.start",
                "global_map.start", "projection.start", "source.start"}));

  const auto rejected = node->set_parameter(
      rclcpp::Parameter("plugins.backend.type", "zkyd_mola_test/DoesNotExist"));
  EXPECT_FALSE(rejected.successful);
  EXPECT_NE(rejected.reason.find("deactivate"), std::string::npos);

  zkyd::test_plugins::resetLifecycleEvents();
  const auto& stopped = node->deactivate(callback_return);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(stopped.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(zkyd::test_plugins::lifecycleEvents(),
            (std::vector<std::string>{"source.stop", "projection.stop",
                                      "global_map.stop", "backend.stop",
                                      "registration.stop", "detector.stop"}));

  const auto& unconfigured = node->cleanup(callback_return);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(unconfigured.id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(SlamLifecycleNodeTest, FailedClassLoadIsTransactional) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  const auto changed = node->set_parameter(
      rclcpp::Parameter("plugins.backend.type", "zkyd_mola_test/DoesNotExist"));
  ASSERT_TRUE(changed.successful) << changed.reason;

  CallbackReturn callback_return = CallbackReturn::SUCCESS;
  const auto& state = node->configure(callback_return);

  EXPECT_EQ(callback_return, CallbackReturn::FAILURE);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(SlamLifecycleNodeTest, InvalidEngineConfigFailsBeforePluginLoading) {
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("loop_queue_capacity", std::int64_t{0});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::SUCCESS;
  const auto& state = node->configure(callback_return);

  EXPECT_EQ(callback_return, CallbackReturn::FAILURE);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
  EXPECT_TRUE(zkyd::test_plugins::lifecycleEvents().empty());
}

TEST_F(SlamLifecycleNodeTest,
       InvalidLoopMotionThresholdFailsBeforePluginLoading) {
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("loop_max_rotation_deviation_rad", -0.1);
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);
  ASSERT_DOUBLE_EQ(
      node->get_parameter("loop_max_rotation_deviation_rad").as_double(), -0.1);
  zkyd::EngineConfig engine_config;
  engine_config.loop_max_rotation_deviation_rad = -0.1;
  ASSERT_FALSE(zkyd::validateEngineConfig(engine_config).isOk());

  CallbackReturn callback_return = CallbackReturn::SUCCESS;
  const auto& state = node->configure(callback_return);

  EXPECT_EQ(callback_return, CallbackReturn::FAILURE);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
  EXPECT_TRUE(zkyd::test_plugins::lifecycleEvents().empty());
}

}  // namespace
