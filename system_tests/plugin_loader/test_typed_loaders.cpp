#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"
#include "zkyd_mola/plugin_loader/typed_plugin_loader.hpp"

using namespace zkyd;
using namespace zkyd::plugin_loader;

namespace {

std::string metadataPath(const std::string& filename) {
  return std::string{ZKYD_TEST_PLUGIN_SOURCE_DIR} + "/metadata/" + filename;
}

template <typename Loader>
void expectLifecycle(Loader& loader, const std::string& class_id) {
  const auto discovered = loader.discover();
  ASSERT_TRUE(discovered.ok()) << discovered.status.message;
  EXPECT_NE(
      std::find(discovered.value->begin(), discovered.value->end(), class_id),
      discovered.value->end());

  const auto created = loader.create(class_id, "test_instance");
  ASSERT_TRUE(created.ok()) << created.status.message;
  ASSERT_TRUE(*created.value);
  EXPECT_EQ((*created.value)->apiVersion(), kPluginApiVersion);
  EXPECT_TRUE((*created.value)->configure({}).isOk());
  EXPECT_TRUE((*created.value)->resetSession().isOk());
  EXPECT_TRUE((*created.value)->start().isOk());
  EXPECT_EQ((*created.value)->health().state, HealthState::Healthy);
  EXPECT_TRUE((*created.value)->stop().isOk());
}

PluginLoadSpec spec(std::string instance_name, std::string class_id,
                    std::string metadata_file) {
  PluginLoadSpec result;
  result.instance_name = std::move(instance_name);
  result.class_id = std::move(class_id);
  result.manifest_path = metadataPath(metadata_file);
  return result;
}

PluginAssembly validAssembly() {
  PluginAssembly result;
  result.source = spec("source", "zkyd_mola_test/TestSource", "source.yaml");
  result.loop_detector =
      spec("detector", "zkyd_mola_test/TestDetector", "detector.yaml");
  result.registration = spec("registration", "zkyd_mola_test/TestRegistration",
                             "registration.yaml");
  result.backend =
      spec("backend", "zkyd_mola_test/TestBackend", "backend.yaml");
  result.global_map =
      spec("global_map", "zkyd_mola_test/TestGlobalMap", "global_map.yaml");
  result.projection =
      spec("projection", "zkyd_mola_test/TestProjection", "projection.yaml");
  return result;
}

}  // namespace

TEST(TypedPluginLoaders, DiscoverCreateAndRunAllSixLifecycles) {
  SourcePluginLoader source;
  LoopDetectorPluginLoader detector;
  RegistrationPluginLoader registration;
  BackendPluginLoader backend;
  GlobalMapPluginLoader global_map;
  MapProjectionPluginLoader projection;

  expectLifecycle(source, "zkyd_mola_test/TestSource");
  expectLifecycle(detector, "zkyd_mola_test/TestDetector");
  expectLifecycle(registration, "zkyd_mola_test/TestRegistration");
  expectLifecycle(backend, "zkyd_mola_test/TestBackend");
  expectLifecycle(global_map, "zkyd_mola_test/TestGlobalMap");
  expectLifecycle(projection, "zkyd_mola_test/TestProjection");
}

TEST(TypedPluginLoaders, RejectApiMismatchAndWrongBaseWithoutValue) {
  BackendPluginLoader loader;

  const auto bad_api =
      loader.create("zkyd_mola_test/BadApiBackend", "bad_backend");
  const auto wrong_base =
      loader.create("zkyd_mola_test/WrongBase", "wrong_base");

  EXPECT_FALSE(bad_api.ok());
  EXPECT_FALSE(bad_api.value.has_value());
  EXPECT_EQ(bad_api.status.code, ErrorCode::PluginApiMismatch);
  EXPECT_EQ(bad_api.status.module_instance, "bad_backend");
  EXPECT_FALSE(wrong_base.ok());
  EXPECT_FALSE(wrong_base.value.has_value());
  EXPECT_EQ(wrong_base.status.module_instance, "wrong_base");
}

TEST(PluginSetLoader, LoadsAllTypesTransactionallyWithResolvedParameters) {
  PluginSetLoader loader;
  const auto loaded = loader.load(validAssembly());

  ASSERT_TRUE(loaded.ok()) << loaded.status.message;
  EXPECT_EQ(loaded.value->source().name, "source");
  EXPECT_EQ(loaded.value->plugins().loop_detector.name, "detector");
  ASSERT_EQ(loaded.value->plugins().loop_detector.parameters.size(), 1u);
  EXPECT_EQ(std::get<std::int64_t>(
                loaded.value->plugins().loop_detector.parameters.at("marker")),
            11);

  EXPECT_TRUE(loaded.value->source().plugin->configure({}).isOk());
  EXPECT_TRUE(loaded.value->source().plugin->resetSession().isOk());
  EXPECT_TRUE(loaded.value->source().plugin->start().isOk());
  EXPECT_TRUE(loaded.value->source().plugin->stop().isOk());

  Engine engine;
  EXPECT_TRUE(engine.configure(EngineConfig{}, loaded.value->plugins()).isOk());
  EXPECT_TRUE(engine.activate().isOk());
  EXPECT_TRUE(engine.deactivate().isOk());
}

TEST(PluginSetLoader, FailureReturnsNoPartiallyLoadedSet) {
  PluginSetLoader loader;
  PluginAssembly bad_api = validAssembly();
  bad_api.backend =
      spec("backend", "zkyd_mola_test/BadApiBackend", "bad_api_backend.yaml");
  PluginAssembly wrong_base = validAssembly();
  wrong_base.backend =
      spec("backend", "zkyd_mola_test/WrongBase", "wrong_base.yaml");

  const auto bad_api_result = loader.load(bad_api);
  const auto wrong_base_result = loader.load(wrong_base);

  EXPECT_FALSE(bad_api_result.ok());
  EXPECT_FALSE(bad_api_result.value.has_value());
  EXPECT_EQ(bad_api_result.status.code, ErrorCode::PluginApiMismatch);
  EXPECT_FALSE(wrong_base_result.ok());
  EXPECT_FALSE(wrong_base_result.value.has_value());
}

TEST(PluginSetLoader, EscapedInstanceKeepsItsClassLoadersAlive) {
  std::weak_ptr<const PluginLoaderBundle> loader_lifetime;
  std::shared_ptr<BackendPlugin> escaped_backend;
  {
    PluginSetLoader loader;
    const auto loaded = loader.load(validAssembly());
    ASSERT_TRUE(loaded.ok()) << loaded.status.message;

    loader_lifetime = loaded.value->loaderLifetime();
    escaped_backend = loaded.value->plugins().backend.plugin;
  }

  ASSERT_TRUE(escaped_backend);
  EXPECT_FALSE(loader_lifetime.expired());
  EXPECT_EQ(escaped_backend->health().state, HealthState::Healthy);

  escaped_backend.reset();
  EXPECT_TRUE(loader_lifetime.expired());
}
