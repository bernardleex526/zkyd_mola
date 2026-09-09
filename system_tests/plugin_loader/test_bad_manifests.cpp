#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>

#include "zkyd_mola/plugin_loader/plugin_config.hpp"
#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"
#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"
#include "zkyd_mola/test_plugins/observability.hpp"

using namespace zkyd;
using namespace zkyd::plugin_loader;

namespace {

std::string metadataPath(const std::string& filename) {
  return std::string{ZKYD_SOURCE_DIR} + "/system_tests/test_plugins/metadata/" +
         filename;
}

PluginLoadSpec spec(std::string instance_name, std::string class_id,
                    std::string metadata_file) {
  return {std::move(instance_name),
          std::move(class_id),
          metadataPath(metadata_file),
          {},
          {}};
}

PluginAssembly validAssembly() {
  return {
      spec("source", "zkyd_mola_test/TestSource", "source.yaml"),
      spec("detector", "zkyd_mola_test/TestDetector", "detector.yaml"),
      spec("registration", "zkyd_mola_test/TestRegistration",
           "registration.yaml"),
      spec("backend", "zkyd_mola_test/TestBackend", "backend.yaml"),
      spec("global_map", "zkyd_mola_test/TestGlobalMap", "global_map.yaml"),
      spec("projection", "zkyd_mola_test/TestProjection", "projection.yaml"),
  };
}

class TemporaryFile {
 public:
  TemporaryFile(std::string stem, const std::string& contents) {
    const auto nonce =
        std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            (std::move(stem) + "-" + std::to_string(nonce) + ".yaml");
    std::ofstream output(path_);
    output << contents;
  }
  ~TemporaryFile() { std::filesystem::remove(path_); }
  std::string path() const { return path_.string(); }

 private:
  std::filesystem::path path_;
};

std::string badArrayConfig() {
  const auto entry = [](const char* name, const char* type,
                        const std::string& manifest, const char* parameters) {
    return std::string{"    name: "} + name + "\n    type: " + type +
           "\n    manifest: " + manifest +
           "\n    required_capabilities: []\n    params: " + parameters + "\n";
  };
  std::string yaml = "plugins:\n";
  yaml += "  source:\n" + entry("source", "zkyd_mola_test/TestSource",
                                metadataPath("source.yaml"), "{}");
  yaml += "  detector:\n" + entry("detector", "zkyd_mola_test/TestDetector",
                                  metadataPath("detector.yaml"), "{}");
  yaml += "  registration:\n" + entry("registration",
                                      "zkyd_mola_test/TestRegistration",
                                      metadataPath("registration.yaml"), "{}");
  yaml += "  backend:\n" + entry("backend", "zkyd_mola_test/TestBackend",
                                 metadataPath("backend.yaml"), "{}");
  yaml +=
      "  global_map:\n" + entry("global_map", "zkyd_mola_test/TestGlobalMap",
                                metadataPath("global_map.yaml"),
                                "{t_base_cloud: [0.0, wrong]}");
  yaml +=
      "  projection:\n" + entry("projection", "zkyd_mola_test/TestProjection",
                                metadataPath("projection.yaml"), "{}");
  return yaml;
}

}  // namespace

TEST(BadManifests, NonexistentClassAndMissingXmlFailBeforeActivation) {
  BackendPluginLoader typed_loader;
  const auto nonexistent =
      typed_loader.create("zkyd_mola_test/DoesNotExist", "missing");
  EXPECT_FALSE(nonexistent.ok());
  EXPECT_EQ(nonexistent.status.code, ErrorCode::PluginNotFound);

  PluginAssembly assembly = validAssembly();
  assembly.backend = spec("backend", "zkyd_mola_test/NotExportedBackend",
                          "not_exported_backend.yaml");
  PluginSetLoader loader;
  const auto missing_xml = loader.load(assembly);
  EXPECT_FALSE(missing_xml.ok());
  EXPECT_FALSE(missing_xml.value.has_value());
  EXPECT_EQ(missing_xml.status.code, ErrorCode::PluginNotFound);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST(BadManifests, WrongBaseAndObjectApiMismatchLeaveNoPartialSet) {
  PluginSetLoader loader;
  PluginAssembly wrong_base = validAssembly();
  wrong_base.backend =
      spec("backend", "zkyd_mola_test/WrongBase", "wrong_base.yaml");
  PluginAssembly bad_api = validAssembly();
  bad_api.backend =
      spec("backend", "zkyd_mola_test/BadApiBackend", "bad_api_backend.yaml");

  const auto wrong_base_result = loader.load(wrong_base);
  const auto bad_api_result = loader.load(bad_api);

  EXPECT_FALSE(wrong_base_result.ok());
  EXPECT_FALSE(wrong_base_result.value.has_value());
  EXPECT_FALSE(bad_api_result.ok());
  EXPECT_FALSE(bad_api_result.value.has_value());
  EXPECT_EQ(bad_api_result.status.code, ErrorCode::PluginApiMismatch);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST(BadManifests, MetadataApiDuplicateIdAndUnknownParameterAreRejected) {
  TemporaryFile api_two("zkyd-api-two",
                        "class_id: zkyd_mola_test/FutureBackend\n"
                        "base_class: zkyd::BackendPlugin\n"
                        "api_version: 3\n"
                        "capabilities: [pose_graph]\n"
                        "parameters: {}\n");
  const auto api_result = parsePluginMetadata(api_two.path());
  const auto duplicate = parsePluginCatalog(
      {metadataPath("backend.yaml"), metadataPath("backend.yaml")});
  PluginAssembly unknown_parameter = validAssembly();
  unknown_parameter.loop_detector.parameters["unknown"] = std::int64_t{7};
  PluginSetLoader loader;
  const auto parameter_result = loader.load(unknown_parameter);

  EXPECT_FALSE(api_result.ok());
  EXPECT_EQ(api_result.status.code, ErrorCode::PluginApiMismatch);
  EXPECT_FALSE(duplicate.ok());
  EXPECT_FALSE(parameter_result.ok());
  EXPECT_EQ(parameter_result.status.code, ErrorCode::InvalidConfig);
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}

TEST(BadManifests, MixedTypeArrayInConfigIsRejected) {
  TemporaryFile config("zkyd-bad-array", badArrayConfig());

  const auto result = loadPluginAssemblyConfig(config.path());

  EXPECT_FALSE(result.ok());
  EXPECT_FALSE(result.value.has_value());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
  EXPECT_EQ(result.status.module_instance, config.path());
  EXPECT_EQ(zkyd::test_plugins::livePluginCount(), 0);
}
