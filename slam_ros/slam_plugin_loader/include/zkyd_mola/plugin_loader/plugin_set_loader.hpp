#pragma once

#include <memory>
#include <string>
#include <vector>

#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/plugin_loader/typed_plugin_loader.hpp"

namespace zkyd::plugin_loader {

struct PluginLoadSpec {
  std::string instance_name;
  std::string class_id;
  std::string manifest_path;
  ParameterMap parameters;
  std::vector<std::string> required_capabilities;
};

struct PluginAssembly {
  PluginLoadSpec source;
  PluginLoadSpec loop_detector;
  PluginLoadSpec registration;
  PluginLoadSpec backend;
  PluginLoadSpec global_map;
  PluginLoadSpec projection;
};

struct PluginLoaderBundle {
  SourcePluginLoader source;
  LoopDetectorPluginLoader loop_detector;
  RegistrationPluginLoader registration;
  BackendPluginLoader backend;
  GlobalMapPluginLoader global_map;
  MapProjectionPluginLoader projection;
};

struct LoadedPluginDiagnostic {
  std::string role;
  std::string instance_name;
  std::string class_id;
  std::string manifest_path;
};

class LoadedPluginSet {
 public:
  LoadedPluginSet(std::shared_ptr<PluginLoaderBundle> loaders,
                  PluginInstance<LmrSourcePlugin> source, PluginSet plugins,
                  std::vector<LoadedPluginDiagnostic> diagnostics);

  const PluginInstance<LmrSourcePlugin>& source() const noexcept {
    return source_;
  }
  const PluginSet& plugins() const noexcept { return plugins_; }
  const std::vector<LoadedPluginDiagnostic>& diagnostics() const noexcept {
    return diagnostics_;
  }
  std::weak_ptr<const PluginLoaderBundle> loaderLifetime() const noexcept {
    return loaders_;
  }

 private:
  // Declared first so it is destroyed last. pluginlib class loaders must
  // outlive every instance created by them.
  std::shared_ptr<PluginLoaderBundle> loaders_;
  PluginInstance<LmrSourcePlugin> source_;
  PluginSet plugins_;
  std::vector<LoadedPluginDiagnostic> diagnostics_;
};

class PluginSetLoader {
 public:
  PluginSetLoader();

  Result<LoadedPluginSet> load(const PluginAssembly& assembly);

 private:
  std::shared_ptr<PluginLoaderBundle> loaders_;
};

}  // namespace zkyd::plugin_loader
