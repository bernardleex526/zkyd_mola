#include <gtest/gtest.h>

#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"
#include "zkyd_mola/ros/lmr_source_plugin.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

using namespace zkyd;
using namespace zkyd::plugin_loader;

namespace {

class TemporaryManifest {
 public:
  explicit TemporaryManifest(const std::string& yaml) {
    const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
    directory_ = std::filesystem::temp_directory_path() /
                 ("zkyd-plugin-metadata-" + std::to_string(nonce));
    std::filesystem::create_directories(directory_);
    path_ = directory_ / "plugin_description.yaml";
    std::ofstream output(path_);
    output << yaml;
  }

  ~TemporaryManifest() { std::filesystem::remove_all(directory_); }

  std::string path() const { return path_.string(); }

 private:
  std::filesystem::path directory_;
  std::filesystem::path path_;
};

std::string validManifest(
    const std::string& class_id = "zkyd_mola/TestBackend") {
  return "class_id: " + class_id + R"(
base_class: zkyd::BackendPlugin
api_version: 2
capabilities: [mapping, loop_closure]
parameters:
  iterations:
    type: int64
    required: false
    default: 10
    minimum: 1
    maximum: 100
  mode:
    type: string
    required: true
    allowed: [fast, accurate]
)";
}

void expectManifestError(const Status& status, ErrorCode code,
                         const std::string& path) {
  EXPECT_EQ(status.code, code);
  EXPECT_EQ(status.module_instance, path);
  EXPECT_FALSE(status.operation.empty());
  EXPECT_FALSE(status.message.empty());
}

}  // namespace

static_assert(std::is_base_of_v<PluginBase, LmrSourcePlugin>);

TEST(PluginMetadata, ParsesImmutableMetadataAndAppliesDefaults) {
  TemporaryManifest manifest(validManifest());

  const auto parsed =
      parsePluginMetadata(manifest.path(), "zkyd::BackendPlugin");

  ASSERT_TRUE(parsed.ok());
  EXPECT_EQ(parsed.value->manifestPath(), manifest.path());
  EXPECT_EQ(parsed.value->classId(), "zkyd_mola/TestBackend");
  EXPECT_EQ(parsed.value->baseClass(), "zkyd::BackendPlugin");
  EXPECT_EQ(parsed.value->apiVersion(), kPluginApiVersion);
  ASSERT_EQ(parsed.value->capabilities().size(), 2u);
  ASSERT_EQ(parsed.value->parameters().size(), 2u);

  ParameterMap supplied;
  supplied.emplace("mode", std::string{"accurate"});
  const auto resolved = validatePluginParameters(*parsed.value, supplied);

  ASSERT_TRUE(resolved.ok());
  ASSERT_EQ(resolved.value->size(), 2u);
  EXPECT_EQ(std::get<std::int64_t>(resolved.value->at("iterations")), 10);
  EXPECT_EQ(std::get<std::string>(resolved.value->at("mode")), "accurate");
}

TEST(PluginMetadata, RejectsMissingOrUnknownTopLevelFields) {
  TemporaryManifest missing(R"(
base_class: zkyd::BackendPlugin
api_version: 2
capabilities: [mapping]
parameters: {}
)");
  TemporaryManifest unknown(validManifest() + "unexpected: true\n");

  const auto missing_result = parsePluginMetadata(missing.path());
  const auto unknown_result = parsePluginMetadata(unknown.path());

  ASSERT_FALSE(missing_result.ok());
  ASSERT_FALSE(unknown_result.ok());
  expectManifestError(missing_result.status, ErrorCode::InvalidConfig,
                      missing.path());
  expectManifestError(unknown_result.status, ErrorCode::InvalidConfig,
                      unknown.path());
}

TEST(PluginMetadata, RejectsApiVersionAndBaseClassMismatch) {
  std::string wrong_version = validManifest();
  const std::string version_marker = "api_version: 2";
  wrong_version.replace(wrong_version.find(version_marker),
                        version_marker.size(), "api_version: 3");
  TemporaryManifest api_manifest(wrong_version);
  TemporaryManifest base_manifest(validManifest());

  const auto api_result = parsePluginMetadata(api_manifest.path());
  const auto base_result =
      parsePluginMetadata(base_manifest.path(), "zkyd::GlobalMapPlugin");

  ASSERT_FALSE(api_result.ok());
  ASSERT_FALSE(base_result.ok());
  expectManifestError(api_result.status, ErrorCode::PluginApiMismatch,
                      api_manifest.path());
  expectManifestError(base_result.status, ErrorCode::InvalidConfig,
                      base_manifest.path());
}

TEST(PluginMetadata, RejectsMissingCapabilitiesAndDuplicateClassIds) {
  std::string no_capability = validManifest();
  const std::string capability_marker =
      "capabilities: [mapping, loop_closure]";
  no_capability.replace(no_capability.find(capability_marker),
                        capability_marker.size(), "capabilities: []");
  TemporaryManifest empty_capabilities(no_capability);
  TemporaryManifest first(validManifest("zkyd_mola/Duplicate"));
  TemporaryManifest second(validManifest("zkyd_mola/Duplicate"));

  const auto empty_result = parsePluginMetadata(empty_capabilities.path());
  const auto duplicate_result =
      parsePluginCatalog({first.path(), second.path()});

  ASSERT_FALSE(empty_result.ok());
  ASSERT_FALSE(duplicate_result.ok());
  expectManifestError(empty_result.status, ErrorCode::InvalidConfig,
                      empty_capabilities.path());
  expectManifestError(duplicate_result.status, ErrorCode::InvalidConfig,
                      second.path());
}

TEST(PluginMetadata, RejectsUnknownMissingAndWronglyTypedParameters) {
  TemporaryManifest manifest(validManifest());
  const auto parsed = parsePluginMetadata(manifest.path());
  ASSERT_TRUE(parsed.ok());

  ParameterMap unknown{{"mode", std::string{"fast"}},
                       {"surprise", true}};
  ParameterMap missing;
  ParameterMap wrong_type{{"mode", std::int64_t{1}}};

  const auto unknown_result =
      validatePluginParameters(*parsed.value, unknown);
  const auto missing_result =
      validatePluginParameters(*parsed.value, missing);
  const auto type_result =
      validatePluginParameters(*parsed.value, wrong_type);

  ASSERT_FALSE(unknown_result.ok());
  ASSERT_FALSE(missing_result.ok());
  ASSERT_FALSE(type_result.ok());
  expectManifestError(unknown_result.status, ErrorCode::InvalidConfig,
                      manifest.path());
  expectManifestError(missing_result.status, ErrorCode::InvalidConfig,
                      manifest.path());
  expectManifestError(type_result.status, ErrorCode::InvalidConfig,
                      manifest.path());
}

TEST(PluginMetadata, EnforcesNumericBoundsAndStringAllowedValues) {
  TemporaryManifest manifest(validManifest());
  const auto parsed = parsePluginMetadata(manifest.path());
  ASSERT_TRUE(parsed.ok());

  ParameterMap below_minimum{{"iterations", std::int64_t{0}},
                             {"mode", std::string{"fast"}}};
  ParameterMap disallowed{{"mode", std::string{"turbo"}}};

  const auto minimum_result =
      validatePluginParameters(*parsed.value, below_minimum);
  const auto allowed_result =
      validatePluginParameters(*parsed.value, disallowed);

  ASSERT_FALSE(minimum_result.ok());
  ASSERT_FALSE(allowed_result.ok());
  expectManifestError(minimum_result.status, ErrorCode::InvalidConfig,
                      manifest.path());
  expectManifestError(allowed_result.status, ErrorCode::InvalidConfig,
                      manifest.path());
}


TEST(PluginMetadata, RejectsPreviousCoreLayoutBeforePluginLoad) {
  std::string old_version = validManifest();
  const std::string marker = "api_version: 2";
  old_version.replace(old_version.find(marker), marker.size(), "api_version: 1");
  TemporaryManifest manifest(old_version);
  const auto result = parsePluginMetadata(manifest.path());
  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::PluginApiMismatch);
}
