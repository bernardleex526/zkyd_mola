#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace zkyd::plugin_loader {
namespace {

Status metadataError(const std::string& path, std::string operation,
                     std::string message,
                     ErrorCode code = ErrorCode::InvalidConfig) {
  return Status::error(code, path, std::move(operation), std::move(message));
}

bool hasExactKeys(const YAML::Node& node,
                  const std::set<std::string>& expected) {
  if (!node.IsMap() || node.size() != expected.size()) {
    return false;
  }
  for (const auto& entry : node) {
    if (!entry.first.IsScalar() ||
        expected.count(entry.first.as<std::string>()) == 0U) {
      return false;
    }
  }
  return true;
}

bool hasOnlyKeys(const YAML::Node& node,
                 const std::set<std::string>& allowed) {
  if (!node.IsMap()) {
    return false;
  }
  for (const auto& entry : node) {
    if (!entry.first.IsScalar() ||
        allowed.count(entry.first.as<std::string>()) == 0U) {
      return false;
    }
  }
  return true;
}

std::optional<ParameterType> parseType(const std::string& name) {
  if (name == "bool") {
    return ParameterType::Bool;
  }
  if (name == "int64") {
    return ParameterType::Int64;
  }
  if (name == "double") {
    return ParameterType::Double;
  }
  if (name == "string") {
    return ParameterType::String;
  }
  if (name == "int64_array") {
    return ParameterType::Int64Array;
  }
  if (name == "double_array") {
    return ParameterType::DoubleArray;
  }
  if (name == "string_array") {
    return ParameterType::StringArray;
  }
  return std::nullopt;
}

Result<ParameterValue> parseValue(const YAML::Node& node, ParameterType type,
                                  const std::string& path,
                                  const std::string& operation) {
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
        if (!node.IsSequence()) {
          break;
        }
        std::vector<std::int64_t> values;
        for (const YAML::Node& value : node) {
          values.push_back(value.as<std::int64_t>());
        }
        return Result<ParameterValue>::success(std::move(values));
      }
      case ParameterType::DoubleArray: {
        if (!node.IsSequence()) {
          break;
        }
        std::vector<double> values;
        for (const YAML::Node& value : node) {
          values.push_back(value.as<double>());
        }
        return Result<ParameterValue>::success(std::move(values));
      }
      case ParameterType::StringArray: {
        if (!node.IsSequence()) {
          break;
        }
        std::vector<std::string> values;
        for (const YAML::Node& value : node) {
          values.push_back(value.as<std::string>());
        }
        return Result<ParameterValue>::success(std::move(values));
      }
    }
  } catch (const YAML::Exception&) {
  }
  return Result<ParameterValue>::failure(metadataError(
      path, operation, "parameter value does not match declared type"));
}

bool valueMatchesType(const ParameterValue& value, ParameterType type) {
  switch (type) {
    case ParameterType::Bool:
      return std::holds_alternative<bool>(value);
    case ParameterType::Int64:
      return std::holds_alternative<std::int64_t>(value);
    case ParameterType::Double:
      return std::holds_alternative<double>(value);
    case ParameterType::String:
      return std::holds_alternative<std::string>(value);
    case ParameterType::Int64Array:
      return std::holds_alternative<std::vector<std::int64_t>>(value);
    case ParameterType::DoubleArray:
      return std::holds_alternative<std::vector<double>>(value);
    case ParameterType::StringArray:
      return std::holds_alternative<std::vector<std::string>>(value);
  }
  return false;
}

Status validateValue(const std::string& path, const std::string& name,
                     const ParameterSchema& schema,
                     const ParameterValue& value) {
  if (!valueMatchesType(value, schema.type())) {
    return metadataError(path, "validateParameters",
                         "parameter '" + name + "' has the wrong type");
  }

  std::optional<double> numeric;
  if (const auto* integer = std::get_if<std::int64_t>(&value)) {
    numeric = static_cast<double>(*integer);
  } else if (const auto* real = std::get_if<double>(&value)) {
    if (!std::isfinite(*real)) {
      return metadataError(path, "validateParameters",
                           "parameter '" + name + "' is not finite");
    }
    numeric = *real;
  }
  if (numeric.has_value() && schema.minimum().has_value() &&
      *numeric < *schema.minimum()) {
    return metadataError(path, "validateParameters",
                         "parameter '" + name + "' is below minimum");
  }
  if (numeric.has_value() && schema.maximum().has_value() &&
      *numeric > *schema.maximum()) {
    return metadataError(path, "validateParameters",
                         "parameter '" + name + "' is above maximum");
  }

  if (!schema.allowed().empty()) {
    const auto* text = std::get_if<std::string>(&value);
    if (text == nullptr ||
        std::find(schema.allowed().begin(), schema.allowed().end(), *text) ==
            schema.allowed().end()) {
      return metadataError(path, "validateParameters",
                           "parameter '" + name + "' is not allowed");
    }
  }
  return Status::okStatus();
}

Result<ParameterSchema> parseSchema(const std::string& path,
                                    const std::string& name,
                                    const YAML::Node& node) {
  static const std::set<std::string> allowed_keys{
      "type", "required", "default", "minimum", "maximum", "allowed"};
  const std::string operation = "parseParameterSchema";
  if (!hasOnlyKeys(node, allowed_keys) || !node["type"] ||
      !node["required"]) {
    return Result<ParameterSchema>::failure(metadataError(
        path, operation, "invalid schema for parameter '" + name + "'"));
  }

  try {
    const auto type = parseType(node["type"].as<std::string>());
    if (!type.has_value()) {
      return Result<ParameterSchema>::failure(metadataError(
          path, operation, "unknown type for parameter '" + name + "'"));
    }
    const bool required = node["required"].as<bool>();
    std::optional<double> minimum;
    std::optional<double> maximum;
    if (node["minimum"]) {
      minimum = node["minimum"].as<double>();
    }
    if (node["maximum"]) {
      maximum = node["maximum"].as<double>();
    }
    const bool numeric = *type == ParameterType::Int64 ||
                         *type == ParameterType::Double;
    if ((!numeric && (minimum.has_value() || maximum.has_value())) ||
        (minimum.has_value() && !std::isfinite(*minimum)) ||
        (maximum.has_value() && !std::isfinite(*maximum)) ||
        (minimum.has_value() && maximum.has_value() &&
         *minimum > *maximum)) {
      return Result<ParameterSchema>::failure(metadataError(
          path, operation, "invalid bounds for parameter '" + name + "'"));
    }

    std::vector<std::string> allowed;
    if (node["allowed"]) {
      if (*type != ParameterType::String || !node["allowed"].IsSequence()) {
        return Result<ParameterSchema>::failure(metadataError(
            path, operation,
            "allowed is only valid for string parameter '" + name + "'"));
      }
      for (const YAML::Node& value : node["allowed"]) {
        allowed.push_back(value.as<std::string>());
      }
      if (allowed.empty()) {
        return Result<ParameterSchema>::failure(metadataError(
            path, operation, "allowed is empty for parameter '" + name +
                                 "'"));
      }
    }

    std::optional<ParameterValue> default_value;
    if (node["default"]) {
      auto parsed = parseValue(node["default"], *type, path, operation);
      if (!parsed.ok()) {
        return Result<ParameterSchema>::failure(parsed.status);
      }
      default_value = std::move(*parsed.value);
    }
    ParameterSchema schema(*type, required, std::move(default_value), minimum,
                           maximum, std::move(allowed));
    if (schema.defaultValue().has_value()) {
      const Status status =
          validateValue(path, name, schema, *schema.defaultValue());
      if (!status.isOk()) {
        return Result<ParameterSchema>::failure(status);
      }
    }
    return Result<ParameterSchema>::success(std::move(schema));
  } catch (const YAML::Exception& exception) {
    return Result<ParameterSchema>::failure(
        metadataError(path, operation, exception.what()));
  }
}

}  // namespace

ParameterSchema::ParameterSchema(
    ParameterType type, bool required,
    std::optional<ParameterValue> default_value,
    std::optional<double> minimum, std::optional<double> maximum,
    std::vector<std::string> allowed)
    : type_(type),
      required_(required),
      default_value_(std::move(default_value)),
      minimum_(minimum),
      maximum_(maximum),
      allowed_(std::move(allowed)) {}

PluginMetadata::PluginMetadata(
    std::string manifest_path, std::string class_id, std::string base_class,
    std::uint32_t api_version, std::vector<std::string> capabilities,
    std::map<std::string, ParameterSchema> parameters)
    : manifest_path_(std::move(manifest_path)),
      class_id_(std::move(class_id)),
      base_class_(std::move(base_class)),
      api_version_(api_version),
      capabilities_(std::move(capabilities)),
      parameters_(std::move(parameters)) {}

Result<PluginMetadata> parsePluginMetadata(
    const std::string& manifest_path,
    const std::string& expected_base_class) {
  try {
    const YAML::Node root = YAML::LoadFile(manifest_path);
    static const std::set<std::string> top_level_keys{
        "class_id", "base_class", "api_version", "capabilities",
        "parameters"};
    if (!hasExactKeys(root, top_level_keys)) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata",
          "metadata must contain exactly the five contracted fields"));
    }

    const std::string class_id = root["class_id"].as<std::string>();
    const std::string base_class = root["base_class"].as<std::string>();
    const std::uint32_t api_version = root["api_version"].as<std::uint32_t>();
    if (class_id.empty() || base_class.empty()) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata", "class identifiers are empty"));
    }
    if (api_version != kPluginApiVersion) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata", "plugin API version mismatch",
          ErrorCode::PluginApiMismatch));
    }
    if (!expected_base_class.empty() && base_class != expected_base_class) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata", "plugin base class mismatch"));
    }

    if (!root["capabilities"].IsSequence() ||
        root["capabilities"].size() == 0U) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata", "capabilities must not be empty"));
    }
    std::vector<std::string> capabilities;
    std::set<std::string> unique_capabilities;
    for (const YAML::Node& entry : root["capabilities"]) {
      const std::string capability = entry.as<std::string>();
      if (capability.empty() || !unique_capabilities.insert(capability).second) {
        return Result<PluginMetadata>::failure(metadataError(
            manifest_path, "parseMetadata", "invalid capability"));
      }
      capabilities.push_back(capability);
    }

    if (!root["parameters"].IsMap()) {
      return Result<PluginMetadata>::failure(metadataError(
          manifest_path, "parseMetadata", "parameters must be a map"));
    }
    std::map<std::string, ParameterSchema> parameters;
    for (const auto& entry : root["parameters"]) {
      const std::string name = entry.first.as<std::string>();
      if (name.empty()) {
        return Result<PluginMetadata>::failure(metadataError(
            manifest_path, "parseMetadata", "parameter name is empty"));
      }
      auto schema = parseSchema(manifest_path, name, entry.second);
      if (!schema.ok()) {
        return Result<PluginMetadata>::failure(schema.status);
      }
      parameters.emplace(name, std::move(*schema.value));
    }

    return Result<PluginMetadata>::success(PluginMetadata(
        manifest_path, class_id, base_class, api_version,
        std::move(capabilities), std::move(parameters)));
  } catch (const std::exception& exception) {
    return Result<PluginMetadata>::failure(metadataError(
        manifest_path, "parseMetadata", exception.what()));
  }
}

Result<std::vector<PluginMetadata>> parsePluginCatalog(
    const std::vector<std::string>& manifest_paths) {
  std::vector<PluginMetadata> catalog;
  std::set<std::string> class_ids;
  for (const std::string& path : manifest_paths) {
    auto metadata = parsePluginMetadata(path);
    if (!metadata.ok()) {
      return Result<std::vector<PluginMetadata>>::failure(metadata.status);
    }
    if (!class_ids.insert(metadata.value->classId()).second) {
      return Result<std::vector<PluginMetadata>>::failure(metadataError(
          path, "parseCatalog", "duplicate plugin class id"));
    }
    catalog.push_back(std::move(*metadata.value));
  }
  return Result<std::vector<PluginMetadata>>::success(std::move(catalog));
}

Result<ParameterMap> validatePluginParameters(
    const PluginMetadata& metadata, const ParameterMap& supplied) {
  ParameterMap resolved;
  for (const auto& entry : supplied) {
    const auto schema = metadata.parameters().find(entry.first);
    if (schema == metadata.parameters().end()) {
      return Result<ParameterMap>::failure(metadataError(
          metadata.manifestPath(), "validateParameters",
          "unknown parameter '" + entry.first + "'"));
    }
    const Status status = validateValue(metadata.manifestPath(), entry.first,
                                        schema->second, entry.second);
    if (!status.isOk()) {
      return Result<ParameterMap>::failure(status);
    }
    resolved.emplace(entry.first, entry.second);
  }

  for (const auto& entry : metadata.parameters()) {
    if (resolved.count(entry.first) != 0U) {
      continue;
    }
    if (entry.second.defaultValue().has_value()) {
      resolved.emplace(entry.first, *entry.second.defaultValue());
    } else if (entry.second.required()) {
      return Result<ParameterMap>::failure(metadataError(
          metadata.manifestPath(), "validateParameters",
          "required parameter '" + entry.first + "' is missing"));
    }
  }
  return Result<ParameterMap>::success(std::move(resolved));
}

}  // namespace zkyd::plugin_loader
