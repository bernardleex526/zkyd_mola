#include <gtest/gtest.h>

#include <algorithm>
#include <string>

#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/plugin_loader/plugin_config.hpp"
#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"
#include "zkyd_mola/test_plugins/observability.hpp"

using namespace zkyd;
using namespace zkyd::plugin_loader;

namespace {

struct StackObservation {
  std::string detector_class_id;
  std::string detector_instance_name;
  double marker = 0.0;
};

StackObservation runFreshProcess(const std::string& config_file) {
  const auto assembly = loadPluginAssemblyConfig(config_file);
  EXPECT_TRUE(assembly.ok()) << assembly.status.message;
  if (!assembly.ok()) return {};

  PluginSetLoader loader;
  const auto loaded = loader.load(*assembly.value);
  EXPECT_TRUE(loaded.ok()) << loaded.status.message;
  if (!loaded.ok()) return {};

  const auto diagnostic = std::find_if(
      loaded.value->diagnostics().begin(), loaded.value->diagnostics().end(),
      [](const auto& entry) { return entry.role == "detector"; });
  EXPECT_NE(diagnostic, loaded.value->diagnostics().end());

  Engine engine;
  EXPECT_TRUE(engine.configure(EngineConfig{}, loaded.value->plugins()).isOk());
  EXPECT_TRUE(engine.activate().isOk());
  const auto marker =
      loaded.value->plugins().loop_detector.plugin->detect(LocalMapFrame{});
  EXPECT_TRUE(marker.ok()) << marker.status.message;
  EXPECT_EQ(marker.value->size(), 1U);
  EXPECT_TRUE(engine.deactivate().isOk());

  StackObservation result;
  if (diagnostic != loaded.value->diagnostics().end()) {
    result.detector_class_id = diagnostic->class_id;
    result.detector_instance_name = diagnostic->instance_name;
  }
  if (marker.ok() && !marker.value->empty()) {
    result.marker = marker.value->front().descriptor_score;
  }
  return result;
}

std::string configPath(const char* filename) {
  return std::string{ZKYD_SOURCE_DIR} + "/config/plugins/" + filename;
}

}  // namespace

TEST(ConfigSwitch, RestartLoadsDifferentClassAndParametersWithoutEngineChange) {
  ASSERT_EQ(zkyd::test_plugins::livePluginCount(), 0);

  const StackObservation stack_a =
      runFreshProcess(configPath("synthetic_stack_a.yaml"));
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
  const StackObservation stack_b =
      runFreshProcess(configPath("synthetic_stack_b.yaml"));
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);

  EXPECT_EQ(stack_a.detector_class_id, "zkyd_mola_test/TestDetector");
  EXPECT_EQ(stack_a.detector_instance_name, "detector_a");
  EXPECT_DOUBLE_EQ(stack_a.marker, 11.0);
  EXPECT_EQ(stack_b.detector_class_id, "zkyd_mola_test/TestDetectorAlternate");
  EXPECT_EQ(stack_b.detector_instance_name, "detector_b");
  EXPECT_DOUBLE_EQ(stack_b.marker, 22.0);
}
