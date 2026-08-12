#include "zkyd_mola/plugin_loader/plugin_config.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdint>
#include <exception>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"
#include "zkyd_mola/plugin_loader/typed_plugin_loader.hpp"

namespace zkyd::plugin_loader {
namespace {

Status configError(const std::string& config_path, std::string operation,
                   std::string message) {
  return Status::error(ErrorCode::InvalidConfig, config_path,
                       std::move(operation), std::move(message));
}

bool hasExactKeys(const YAML::Node& node,
                  const std::set<std::string>& expected) {
  if (!node.IsMap() || node.size() != expected.size()) return false;
  for (const auto& entry : node) {
    if (!entry.first.IsScalar() ||
        expected.count(entry.first.as<std::string>()) == 0U) {
      return false;
    }
  }
  return true;
}

Result<ParameterValue> parseParameterValue(const YAML::Node& node,
                                           ParameterType type,
                                           const std::string& config_path,
                                           const std::string& name) {
  try {
    switch (type) {
      case ParameterType::Bool:
        return Result<ParameterValue>::success(node.as<bool>());
      case ParameterType::Int64:
        return Result<ParameterValue>::success(node.as<std::int64_t>());
      case ParameterType::Double:
        return Result<ParameterValue>::success(node.as<double>());
      case ParameterType::String:
        return Result<ParameterValue>::success(node.as<std::string>());
      case ParameterType::Int64Array: {
        if (!node.IsSequence()) break;
        std::vector<std::int64_t> values;
        values.reserve(node.size());
        for (const auto& entry : node)
          values.push_back(entry.as<std::int64_t>());
        return Result<ParameterValue>::success(std::move(values));
      }
      case ParameterType::DoubleArray: {
        if (!node.IsSequence()) break;
        std::vector<double> values;
        values.reserve(node.size());
        for (const auto& entry : node) values.push_back(entry.as<double>());
        return Result<ParameterValue>::success(std::move(values));
      }
      case ParameterType::StringArray: {
        if (!node.IsSequence()) break;
        std::vector<std::string> values;
        values.reserve(node.size());
        for (const auto& entry : node) {
          values.push_back(entry.as<std::string>());
        }
        return Result<ParameterValue>::success(std::move(values));
      }
    }
  } catch (const YAML::Exception&) {
  }
  return Result<ParameterValue>::failure(
      configError(config_path, "parseParameters",
                  "parameter '" + name + "' does not match its manifest type"));
}

Result<PluginLoadSpec> parseSpec(const YAML::Node& node,
                                 const std::string& role,
                                 const std::string& expected_base,
                                 const std::filesystem::path& config_path) {
  static const std::set<std::string> keys{"name", "type", "manifest",
                                          "required_capabilities", "params"};
  const std::string path = config_path.string();
  if (!hasExactKeys(node, keys) || !node["name"].IsScalar() ||
      !node["type"].IsScalar() || !node["manifest"].IsScalar() ||
      !node["required_capabilities"].IsSequence() || !node["params"].IsMap()) {
    return Result<PluginLoadSpec>::failure(
        configError(path, "parsePluginSpec",
                    "invalid plugin entry for role '" + role + "'"));
  }

  try {
    PluginLoadSpec spec;
    spec.instance_name = node["name"].as<std::string>();
    spec.class_id = node["type"].as<std::string>();
    std::filesystem::path manifest = node["manifest"].as<std::string>();
    if (manifest.is_relative()) manifest = config_path.parent_path() / manifest;
    spec.manifest_path = manifest.lexically_normal().string();
    if (spec.instance_name.empty() || spec.class_id.empty() ||
        spec.manifest_path.empty()) {
      return Result<PluginLoadSpec>::failure(
          configError(path, "parsePluginSpec",
                      "empty plugin identity for role '" + role + "'"));
    }
    for (const auto& capability : node["required_capabilities"]) {
      const std::string value = capability.as<std::string>();
      if (value.empty()) {
        return Result<PluginLoadSpec>::failure(
            configError(path, "parsePluginSpec",
                        "empty capability for role '" + role + "'"));
      }
      spec.required_capabilities.push_back(value);
    }

    const auto metadata =
        parsePluginMetadata(spec.manifest_path, expected_base);
    if (!metadata.ok()) {
      Status status = metadata.status;
      status.operation = "parsePluginSpec";
      return Result<PluginLoadSpec>::failure(std::move(status));
    }
    if (metadata.value->classId() != spec.class_id) {
      return Result<PluginLoadSpec>::failure(configError(
          path, "parsePluginSpec",
          "configured type does not match manifest for role '" + role + "'"));
    }

    ParameterMap supplied;
    for (const auto& parameter : node["params"]) {
      const std::string name = parameter.first.as<std::string>();
      const auto schema = metadata.value->parameters().find(name);
      if (schema == metadata.value->parameters().end()) {
        return Result<PluginLoadSpec>::failure(configError(
            path, "parseParameters", "unknown parameter '" + name + "'"));
      }
      auto value = parseParameterValue(parameter.second, schema->second.type(),
                                       path, name);
      if (!value.ok()) return Result<PluginLoadSpec>::failure(value.status);
      supplied.emplace(name, std::move(*value.value));
    }
    auto resolved = validatePluginParameters(*metadata.value, supplied);
    if (!resolved.ok()) {
      Status status = resolved.status;
      status.module_instance = path;
      status.operation = "parseParameters";
      return Result<PluginLoadSpec>::failure(std::move(status));
    }
    spec.parameters = std::move(*resolved.value);
    return Result<PluginLoadSpec>::success(std::move(spec));
  } catch (const YAML::Exception& exception) {
    return Result<PluginLoadSpec>::failure(
        configError(path, "parsePluginSpec", exception.what()));
  }
}

}  // namespace

Result<PluginAssembly> loadPluginAssemblyConfig(
    const std::string& config_path) {
  try {
    const std::filesystem::path absolute_config =
        std::filesystem::absolute(config_path).lexically_normal();
    const YAML::Node root = YAML::LoadFile(absolute_config.string());
    if (!hasExactKeys(root, {"plugins"})) {
      return Result<PluginAssembly>::failure(
          configError(absolute_config.string(), "parseConfig",
                      "config must contain only the plugins map"));
    }
    const YAML::Node plugins = root["plugins"];
    static const std::set<std::string> roles{"source",       "detector",
                                             "registration", "backend",
                                             "global_map",   "projection"};
    if (!hasExactKeys(plugins, roles)) {
      return Result<PluginAssembly>::failure(
          configError(absolute_config.string(), "parseConfig",
                      "plugins must contain exactly the six contracted roles"));
    }

    auto source = parseSpec(plugins["source"], "source", kLmrSourceBaseClass,
                            absolute_config);
    auto detector = parseSpec(plugins["detector"], "detector",
                              kLoopDetectorBaseClass, absolute_config);
    auto registration = parseSpec(plugins["registration"], "registration",
                                  kRegistrationBaseClass, absolute_config);
    auto backend = parseSpec(plugins["backend"], "backend", kBackendBaseClass,
                             absolute_config);
    auto global_map = parseSpec(plugins["global_map"], "global_map",
                                kGlobalMapBaseClass, absolute_config);
    auto projection = parseSpec(plugins["projection"], "projection",
                                kMapProjectionBaseClass, absolute_config);
    const Status* failure = nullptr;
    for (const auto* result : {&source, &detector, &registration, &backend,
                               &global_map, &projection}) {
      if (!result->ok()) {
        failure = &result->status;
        break;
      }
    }
    if (failure != nullptr) {
      return Result<PluginAssembly>::failure(*failure);
    }

    PluginAssembly assembly;
    assembly.source = std::move(*source.value);
    assembly.loop_detector = std::move(*detector.value);
    assembly.registration = std::move(*registration.value);
    assembly.backend = std::move(*backend.value);
    assembly.global_map = std::move(*global_map.value);
    assembly.projection = std::move(*projection.value);
    return Result<PluginAssembly>::success(std::move(assembly));
  } catch (const std::exception& exception) {
    return Result<PluginAssembly>::failure(
        configError(config_path, "parseConfig", exception.what()));
  }
}

}  // namespace zkyd::plugin_loader
