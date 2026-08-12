#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>

#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"

namespace zkyd::plugin_loader {
namespace {

Status invalidSpec(const PluginLoadSpec& spec, std::string message) {
  return Status::error(ErrorCode::InvalidConfig, spec.instance_name, "load",
                       std::move(message));
}

template <typename Base>
struct LoaderRetainedInstance {
  // Destruction is reverse declaration order: plugin first, loaders last.
  std::shared_ptr<PluginLoaderBundle> loaders;
  std::shared_ptr<Base> plugin;
};

template <typename Base>
std::shared_ptr<Base> retainLoaders(
    std::shared_ptr<Base> plugin,
    const std::shared_ptr<PluginLoaderBundle>& loaders) {
  Base* const object = plugin.get();
  auto retained = std::make_shared<LoaderRetainedInstance<Base>>();
  retained->loaders = loaders;
  retained->plugin = std::move(plugin);
  return std::shared_ptr<Base>{retained, object};
}

template <typename Base, typename Loader>
Result<PluginInstance<Base>> loadOne(
    const PluginLoadSpec& spec, const std::string& expected_base,
    Loader& loader, const std::shared_ptr<PluginLoaderBundle>& loaders) {
  if (spec.instance_name.empty() || spec.class_id.empty() ||
      spec.manifest_path.empty()) {
    return Result<PluginInstance<Base>>::failure(invalidSpec(
        spec, "instance_name, class_id, and manifest_path are required"));
  }

  auto metadata = parsePluginMetadata(spec.manifest_path, expected_base);
  if (!metadata.ok()) {
    metadata.status.module_instance = spec.instance_name;
    metadata.status.operation = "load";
    return Result<PluginInstance<Base>>::failure(std::move(metadata.status));
  }
  if (metadata.value->classId() != spec.class_id) {
    return Result<PluginInstance<Base>>::failure(invalidSpec(
        spec, "manifest class_id does not match configured class_id"));
  }

  for (const auto& capability : spec.required_capabilities) {
    const auto& available = metadata.value->capabilities();
    if (std::find(available.begin(), available.end(), capability) ==
        available.end()) {
      return Result<PluginInstance<Base>>::failure(invalidSpec(
          spec, "required capability is not declared: " + capability));
    }
  }

  auto parameters = validatePluginParameters(*metadata.value, spec.parameters);
  if (!parameters.ok()) {
    parameters.status.module_instance = spec.instance_name;
    parameters.status.operation = "load";
    return Result<PluginInstance<Base>>::failure(std::move(parameters.status));
  }

  auto plugin = loader.create(spec.class_id, spec.instance_name);
  if (!plugin.ok()) {
    return Result<PluginInstance<Base>>::failure(std::move(plugin.status));
  }

  PluginInstance<Base> instance;
  instance.name = spec.instance_name;
  instance.parameters = std::move(*parameters.value);
  instance.plugin = retainLoaders(std::move(*plugin.value), loaders);
  return Result<PluginInstance<Base>>::success(std::move(instance));
}

}  // namespace

LoadedPluginSet::LoadedPluginSet(
    std::shared_ptr<PluginLoaderBundle> loaders,
    PluginInstance<LmrSourcePlugin> source, PluginSet plugins,
    std::vector<LoadedPluginDiagnostic> diagnostics)
    : loaders_(std::move(loaders)),
      source_(std::move(source)),
      plugins_(std::move(plugins)),
      diagnostics_(std::move(diagnostics)) {}

PluginSetLoader::PluginSetLoader()
    : loaders_(std::make_shared<PluginLoaderBundle>()) {}

Result<LoadedPluginSet> PluginSetLoader::load(const PluginAssembly& assembly) {
  auto source = loadOne<LmrSourcePlugin>(assembly.source, kLmrSourceBaseClass,
                                         loaders_->source, loaders_);
  if (!source.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(source.status));
  }
  auto loop_detector = loadOne<LoopDetectorPlugin>(
      assembly.loop_detector, kLoopDetectorBaseClass, loaders_->loop_detector,
      loaders_);
  if (!loop_detector.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(loop_detector.status));
  }
  auto registration =
      loadOne<RegistrationPlugin>(assembly.registration, kRegistrationBaseClass,
                                  loaders_->registration, loaders_);
  if (!registration.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(registration.status));
  }
  auto backend = loadOne<BackendPlugin>(assembly.backend, kBackendBaseClass,
                                        loaders_->backend, loaders_);
  if (!backend.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(backend.status));
  }
  auto global_map = loadOne<GlobalMapPlugin>(
      assembly.global_map, kGlobalMapBaseClass, loaders_->global_map, loaders_);
  if (!global_map.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(global_map.status));
  }
  auto projection =
      loadOne<MapProjectionPlugin>(assembly.projection, kMapProjectionBaseClass,
                                   loaders_->projection, loaders_);
  if (!projection.ok()) {
    return Result<LoadedPluginSet>::failure(std::move(projection.status));
  }

  PluginSet plugins;
  plugins.loop_detector = std::move(*loop_detector.value);
  plugins.registration = std::move(*registration.value);
  plugins.backend = std::move(*backend.value);
  plugins.global_map = std::move(*global_map.value);
  plugins.projection = std::move(*projection.value);

  const auto diagnostic = [](const std::string& role,
                             const PluginLoadSpec& spec) {
    return LoadedPluginDiagnostic{role, spec.instance_name, spec.class_id,
                                  spec.manifest_path};
  };
  std::vector<LoadedPluginDiagnostic> diagnostics{
      diagnostic("source", assembly.source),
      diagnostic("detector", assembly.loop_detector),
      diagnostic("registration", assembly.registration),
      diagnostic("backend", assembly.backend),
      diagnostic("global_map", assembly.global_map),
      diagnostic("projection", assembly.projection),
  };

  LoadedPluginSet candidate{loaders_, std::move(*source.value),
                            std::move(plugins), std::move(diagnostics)};
  return Result<LoadedPluginSet>::success(std::move(candidate));
}

}  // namespace zkyd::plugin_loader
