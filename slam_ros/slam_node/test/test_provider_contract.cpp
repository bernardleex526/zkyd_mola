#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <lifecycle_msgs/msg/state.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <slam_interfaces/srv/get_provider_info.hpp>
#include <string>
#include <vector>

#include "zkyd_mola/slam_node/provider_contract.hpp"
#include "zkyd_mola/slam_node/slam_lifecycle_node.hpp"
#include "zkyd_mola/test_plugins/observability.hpp"

namespace {

using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using Mode = zkyd::slam_node::OperatingMode;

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

zkyd::slam_node::CapabilityDerivationInput staticInput() {
  zkyd::slam_node::CapabilityDerivationInput input;
  input.pose_odometry_output = true;
  input.save_map_endpoint = true;
  input.load_map_endpoint = true;
  input.reset_session_endpoint = true;
  input.diagnostics = true;
  return input;
}

zkyd::slam_node::CapabilityDerivationInput fullAssemblyInput() {
  zkyd::slam_node::CapabilityDerivationInput input = staticInput();
  input.source = true;
  input.backend = true;
  input.global_map = true;
  input.projection = true;
  return input;
}

TEST(ProviderContractTest, NormalizesTrimsDeduplicatesAndSorts) {
  const std::vector<std::string> normalized =
      zkyd::slam_node::normalizeCapabilities(
          {" map_output ", "pose", "", "pose", "  save_map", "pose", " "});
  EXPECT_EQ(normalized,
            (std::vector<std::string>{"map_output", "pose", "save_map"}));
}

TEST(ProviderContractTest, RequiredCapabilitiesArePerMode) {
  EXPECT_EQ(zkyd::slam_node::requiredCapabilitiesFor(Mode::Mapping),
            (std::vector<std::string>{"pose", "map_output", "save_map"}));
  // Localization must prove localization_pose; loading a map is not enough.
  EXPECT_EQ(zkyd::slam_node::requiredCapabilitiesFor(Mode::Localization),
            (std::vector<std::string>{"localization_pose", "load_map"}));
  EXPECT_EQ(zkyd::slam_node::requiredCapabilitiesFor(Mode::Validation),
            (std::vector<std::string>{"pose", "health",
                                      "validation_profile:pose_health_smoke"}));
}

TEST(ProviderContractTest, StaticSnapshotContainsEndpointCapabilitiesOnly) {
  const auto snapshot =
      zkyd::slam_node::deriveCapabilitySnapshot(staticInput());
  EXPECT_EQ(snapshot.capabilities,
            (std::vector<std::string>{"health", "load_map",
                                      "session_reset"}));
}

TEST(ProviderContractTest, FullAssemblySnapshotCoversMapping) {
  const auto snapshot =
      zkyd::slam_node::deriveCapabilitySnapshot(fullAssemblyInput());
  EXPECT_EQ(snapshot.capabilities,
            (std::vector<std::string>{
                "health", "load_map", "map_output", "odometry", "pose",
                "save_map", "session_reset",
                "validation_profile:pose_health_smoke"}));
  EXPECT_TRUE(zkyd::slam_node::validateCapabilities(Mode::Mapping,
                                                    snapshot.capabilities)
                  .isOk());
}

TEST(ProviderContractTest, MapOutputAndSaveMapRequireMapRoles) {
  auto input = staticInput();
  input.source = true;
  input.backend = true;
  const auto snapshot = zkyd::slam_node::deriveCapabilitySnapshot(input);
  EXPECT_EQ(snapshot.capabilities,
            (std::vector<std::string>{
                "health", "load_map", "odometry", "pose", "session_reset",
                "validation_profile:pose_health_smoke"}));
  EXPECT_FALSE(zkyd::slam_node::validateCapabilities(Mode::Mapping,
                                                     snapshot.capabilities)
                   .isOk());
}

TEST(ProviderContractTest, ValidationProfileCapabilityRequiresPoseAndHealth) {
  const auto full =
      zkyd::slam_node::deriveCapabilitySnapshot(fullAssemblyInput());
  EXPECT_NE(std::find(full.capabilities.begin(), full.capabilities.end(),
                      std::string{"validation_profile:pose_health_smoke"}),
            full.capabilities.end());

  // Diagnostics present but no pose: profile must not be derived.
  auto no_pose = staticInput();
  no_pose.source = false;
  const auto without_pose =
      zkyd::slam_node::deriveCapabilitySnapshot(no_pose);
  EXPECT_EQ(std::find(without_pose.capabilities.begin(),
                      without_pose.capabilities.end(),
                      std::string{"validation_profile:pose_health_smoke"}),
            without_pose.capabilities.end());

  // Pose present but no diagnostics: profile must not be derived.
  auto no_diagnostics = staticInput();
  no_diagnostics.source = true;
  no_diagnostics.backend = true;
  no_diagnostics.diagnostics = false;
  const auto without_health =
      zkyd::slam_node::deriveCapabilitySnapshot(no_diagnostics);
  EXPECT_EQ(std::find(without_health.capabilities.begin(),
                      without_health.capabilities.end(),
                      std::string{"validation_profile:pose_health_smoke"}),
            without_health.capabilities.end());
}

TEST(ProviderContractTest, ValidationRequiresTheSmokeProfileCapability) {
  // pose + health alone is not enough: the runtime must declare the smoke
  // profile capability, which is exactly what this test checks.
  const auto missing_profile = zkyd::slam_node::validateCapabilities(
      Mode::Validation, {"pose", "health"});
  EXPECT_FALSE(missing_profile.isOk());
  EXPECT_NE(missing_profile.message.find("validation_profile:pose_health_smoke"),
            std::string::npos);

  const auto with_profile = zkyd::slam_node::validateCapabilities(
      Mode::Validation,
      {"pose", "health", "validation_profile:pose_health_smoke"});
  EXPECT_TRUE(with_profile.isOk());
}

TEST(ProviderContractTest, LocalizationPoseOnlyWhenRuntimeDerivesIt) {
  auto input = fullAssemblyInput();
  auto without = zkyd::slam_node::deriveCapabilitySnapshot(input);
  EXPECT_EQ(std::find(without.capabilities.begin(), without.capabilities.end(),
                      std::string{"localization_pose"}),
            without.capabilities.end());
  EXPECT_FALSE(zkyd::slam_node::validateCapabilities(Mode::Localization,
                                                     without.capabilities)
                   .isOk());

  input.localization_pose = true;
  const auto with = zkyd::slam_node::deriveCapabilitySnapshot(input);
  EXPECT_NE(std::find(with.capabilities.begin(), with.capabilities.end(),
                      std::string{"localization_pose"}),
            with.capabilities.end());
  EXPECT_TRUE(zkyd::slam_node::validateCapabilities(Mode::Localization,
                                                    with.capabilities)
                  .isOk());
}

TEST(ProviderContractTest, MissingCapabilitiesAreReported) {
  const auto mapping = zkyd::slam_node::validateCapabilities(
      Mode::Mapping, {"pose", "odometry"});
  EXPECT_FALSE(mapping.isOk());
  EXPECT_EQ(mapping.code, zkyd::ErrorCode::InvalidConfig);
  EXPECT_NE(mapping.message.find("mapping"), std::string::npos);
  EXPECT_NE(mapping.message.find("map_output"), std::string::npos);
  EXPECT_NE(mapping.message.find("save_map"), std::string::npos);

  // pose + load_map is not localization: localization_pose must be named.
  const auto localization = zkyd::slam_node::validateCapabilities(
      Mode::Localization, {"pose", "load_map"});
  EXPECT_FALSE(localization.isOk());
  EXPECT_NE(localization.message.find("localization_pose"),
            std::string::npos);

  const auto validation = zkyd::slam_node::validateCapabilities(
      Mode::Validation, {"pose"});
  EXPECT_FALSE(validation.isOk());
  EXPECT_NE(validation.message.find("health"), std::string::npos);
}

TEST(ProviderContractTest, DuplicateAndUnorderedDeclarationsPass) {
  const auto status = zkyd::slam_node::validateCapabilities(
      Mode::Mapping, {"save_map", "pose", "map_output", "pose"});
  EXPECT_TRUE(status.isOk());
}

class ProviderGateTest : public ::testing::Test {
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

TEST_F(ProviderGateTest, MappingConfigureSucceedsWithDerivedCapabilities) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  CallbackReturn callback_return = CallbackReturn::ERROR;
  const auto& state = node->configure(callback_return);
  EXPECT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  callback_return = CallbackReturn::ERROR;
  const auto& cleaned = node->cleanup(callback_return);
  EXPECT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ValidationSmokeProfileConfigureSucceeds) {
  // Validation only runs the pose_health_smoke profile; this test does not
  // claim full bag validation coverage.
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("mode", std::string{"validation"});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  const auto& state = node->configure(callback_return);
  EXPECT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  callback_return = CallbackReturn::ERROR;
  const auto& cleaned = node->cleanup(callback_return);
  EXPECT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest,
       LocalizationConfigureFailsClosedWithoutLocalizationPose) {
  // The runtime does not inject loaded maps into a localization component,
  // so the derived snapshot lacks localization_pose and the configure gate
  // must fail closed without side effects on the candidate plugins.
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("mode", std::string{"localization"});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::SUCCESS;
  const auto& state = node->configure(callback_return);

  EXPECT_EQ(callback_return, CallbackReturn::FAILURE);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
  EXPECT_TRUE(zkyd::test_plugins::lifecycleEvents().empty());
}

TEST_F(ProviderGateTest, ConfigureRejectsEmptyProviderId) {
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("provider.id", std::string{});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::SUCCESS;
  const auto& state = node->configure(callback_return);

  EXPECT_EQ(callback_return, CallbackReturn::FAILURE);
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
  EXPECT_TRUE(zkyd::test_plugins::lifecycleEvents().empty());
}

TEST_F(ProviderGateTest, ConfigureRejectsOutOfRangeProviderVersion) {
  const std::int64_t overflow = 4294967296LL;  // UINT32_MAX + 1
  const struct Case {
    const char* name;
    std::int64_t major;
    std::int64_t minor;
  } cases[] = {
      {"overflow major", overflow, 0},
      {"negative minor", 1, -1},
  };
  for (const Case& test_case : cases) {
    auto options = validOptions();
    auto overrides = options.parameter_overrides();
    overrides.emplace_back("provider.version.major", test_case.major);
    overrides.emplace_back("provider.version.minor", test_case.minor);
    options.parameter_overrides(overrides);
    auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

    CallbackReturn callback_return = CallbackReturn::SUCCESS;
    const auto& state = node->configure(callback_return);
    EXPECT_EQ(callback_return, CallbackReturn::FAILURE) << test_case.name;
    EXPECT_EQ(state.id(),
              lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
    EXPECT_TRUE(zkyd::test_plugins::lifecycleEvents().empty());
  }
}

TEST_F(ProviderGateTest, ProviderVersionAtUint32MaxIsAccepted) {
  const std::int64_t maximum = 4294967295LL;  // UINT32_MAX
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("provider.version.major", maximum);
  overrides.emplace_back("provider.version.minor", maximum);
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProviderInfoQueryFailsOnOutOfRangeVersion) {
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("provider.version.major", std::int64_t{4294967296LL});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);
  auto client_node =
      std::make_shared<rclcpp::Node>("provider_info_test_client");
  auto client = client_node->create_client<slam_interfaces::srv::GetProviderInfo>(
      "/slam/provider_info");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto future = client->async_send_request(
      std::make_shared<slam_interfaces::srv::GetProviderInfo::Request>());
  executor.spin_until_future_complete(future, std::chrono::seconds(5));
  const auto response = future.get();

  EXPECT_FALSE(response->success);
  EXPECT_NE(response->error_message.find("version"), std::string::npos);
}

TEST_F(ProviderGateTest, ProtectedParametersRejectedWhileInactive) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  const std::vector<rclcpp::Parameter> protected_parameters{
      rclcpp::Parameter("provider.id", std::string{"someone_else"}),
      rclcpp::Parameter("mode", std::string{"validation"}),
      rclcpp::Parameter("frames.map", std::string{"world"}),
      rclcpp::Parameter("plugins.backend.type",
                        std::string{"zkyd_mola_test/DoesNotExist"}),
  };
  for (const rclcpp::Parameter& parameter : protected_parameters) {
    const auto rejected = node->set_parameter(parameter);
    EXPECT_FALSE(rejected.successful) << parameter.get_name();
    EXPECT_NE(rejected.reason.find("cleanup"), std::string::npos)
        << parameter.get_name();
  }

  callback_return = CallbackReturn::ERROR;
  const auto& cleaned = node->cleanup(callback_return);
  EXPECT_EQ(callback_return, CallbackReturn::SUCCESS);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProtectedParametersRejectedWhileActive) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  const auto rejected = node->set_parameter(
      rclcpp::Parameter("provider.id", std::string{"someone_else"}));
  EXPECT_FALSE(rejected.successful);
  EXPECT_NE(rejected.reason.find("cleanup"), std::string::npos);

  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProviderIdentityModifiableWhileUnconfigured) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  const auto id_changed = node->set_parameter(
      rclcpp::Parameter("provider.id", std::string{"custom_provider"}));
  ASSERT_TRUE(id_changed.successful) << id_changed.reason;
  const auto version_changed = node->set_parameter(
      rclcpp::Parameter("provider.version.major", std::int64_t{7}));
  ASSERT_TRUE(version_changed.successful) << version_changed.reason;

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  auto client_node =
      std::make_shared<rclcpp::Node>("provider_info_test_client");
  auto client = client_node->create_client<slam_interfaces::srv::GetProviderInfo>(
      "/slam/provider_info");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto future = client->async_send_request(
      std::make_shared<slam_interfaces::srv::GetProviderInfo::Request>());
  executor.spin_until_future_complete(future, std::chrono::seconds(5));
  const auto response = future.get();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->info.provider_id, "custom_provider");
  EXPECT_EQ(response->info.provider_major, 7u);

  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProviderCapabilitiesIsNotASourceOfTruth) {
  // A bogus override is inert: the gate uses the snapshot derived from the
  // assembled runtime, so mapping still configures successfully even though
  // the override claims only "pose".
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("provider.capabilities",
                         std::vector<std::string>{"pose"});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);

  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);

  // Changing the value is rejected because capabilities are derived from
  // the runtime, not declared by parameters.
  const auto rejected = node->set_parameter(rclcpp::Parameter(
      "provider.capabilities", std::vector<std::string>{"pose", "health"}));
  EXPECT_FALSE(rejected.successful);
  EXPECT_NE(rejected.reason.find("derived"), std::string::npos);

  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProviderInfoReportsStateHealthAndSnapshot) {
  auto node =
      std::make_shared<zkyd::slam_node::SlamLifecycleNode>(validOptions());
  auto client_node =
      std::make_shared<rclcpp::Node>("provider_info_test_client");
  auto client = client_node->create_client<slam_interfaces::srv::GetProviderInfo>(
      "/slam/provider_info");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));

  const auto query = [&]() {
    auto future = client->async_send_request(
        std::make_shared<slam_interfaces::srv::GetProviderInfo::Request>());
    executor.spin_until_future_complete(future, std::chrono::seconds(5));
    EXPECT_TRUE(future.valid());
    return future.get();
  };

  // UNCONFIGURED: degraded health, endpoint-only capabilities.
  auto response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->info.contract_major, 1u);
  EXPECT_EQ(response->info.contract_minor, 0u);
  EXPECT_EQ(response->info.provider_id, "zkyd_mola_slam_node");
  EXPECT_EQ(response->info.mode, slam_interfaces::msg::ProviderInfo::MODE_MAPPING);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
  EXPECT_NE(response->info.health_message.find("unconfigured"),
            std::string::npos);
  EXPECT_EQ(response->info.capabilities,
            (std::vector<std::string>{"health", "load_map",
                                      "session_reset"}));

  // INACTIVE after mapping configure: degraded, full derived snapshot.
  CallbackReturn callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->configure(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
  EXPECT_NE(response->info.health_message.find("inactive"),
            std::string::npos);
  EXPECT_EQ(response->info.capabilities,
            (std::vector<std::string>{
                "health", "load_map", "map_output", "odometry", "pose",
                "save_map", "session_reset",
                "validation_profile:pose_health_smoke"}));

  // ACTIVE: the unified health snapshot folds TF availability in, so the
  // runtime is honestly degraded until the canonical map -> odom TF has
  // been broadcast (no frames are fed in this fixture).
  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->activate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(callback_return, CallbackReturn::SUCCESS);
  response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
  EXPECT_NE(response->info.health_message.find("TF"), std::string::npos);

  // Back to UNCONFIGURED: degraded and endpoint-only capabilities again.
  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->deactivate(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  callback_return = CallbackReturn::ERROR;
  ASSERT_EQ(node->cleanup(callback_return).id(),
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  response = query();
  ASSERT_NE(response, nullptr);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
  EXPECT_EQ(response->info.capabilities,
            (std::vector<std::string>{"health", "load_map",
                                      "session_reset"}));
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST_F(ProviderGateTest, ProviderInfoReflectsConfiguredModeBeforeConfigure) {
  auto options = validOptions();
  auto overrides = options.parameter_overrides();
  overrides.emplace_back("mode", std::string{"localization"});
  options.parameter_overrides(overrides);
  auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);
  auto client_node =
      std::make_shared<rclcpp::Node>("provider_info_test_client");
  auto client = client_node->create_client<slam_interfaces::srv::GetProviderInfo>(
      "/slam/provider_info");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node->get_node_base_interface());
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(5)));
  auto future = client->async_send_request(
      std::make_shared<slam_interfaces::srv::GetProviderInfo::Request>());
  executor.spin_until_future_complete(future, std::chrono::seconds(5));
  const auto response = future.get();

  EXPECT_TRUE(response->success) << response->error_message;
  EXPECT_EQ(response->info.mode,
            slam_interfaces::msg::ProviderInfo::MODE_LOCALIZATION);
  EXPECT_EQ(response->info.lifecycle_state,
            lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(response->info.health,
            slam_interfaces::msg::ProviderInfo::HEALTH_DEGRADED);
}

}  // namespace
