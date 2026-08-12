#pragma once

#include "zkyd_mola/core/parameters.hpp"
#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/core/status.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace zkyd::plugin_loader {

enum class ParameterType {
  Bool,
  Int64,
  Double,
  String,
  Int64Array,
  DoubleArray,
  StringArray,
};

class ParameterSchema {
 public:
  ParameterSchema(ParameterType type, bool required,
                  std::optional<ParameterValue> default_value,
                  std::optional<double> minimum,
                  std::optional<double> maximum,
                  std::vector<std::string> allowed);

  ParameterType type() const noexcept { return type_; }
  bool required() const noexcept { return required_; }
  const std::optional<ParameterValue>& defaultValue() const noexcept {
    return default_value_;
  }
  const std::optional<double>& minimum() const noexcept { return minimum_; }
  const std::optional<double>& maximum() const noexcept { return maximum_; }
  const std::vector<std::string>& allowed() const noexcept { return allowed_; }

 private:
  ParameterType type_;
  bool required_;
  std::optional<ParameterValue> default_value_;
  std::optional<double> minimum_;
  std::optional<double> maximum_;
  std::vector<std::string> allowed_;
};

class PluginMetadata {
 public:
  PluginMetadata(std::string manifest_path, std::string class_id,
                 std::string base_class, std::uint32_t api_version,
                 std::vector<std::string> capabilities,
                 std::map<std::string, ParameterSchema> parameters);

  const std::string& manifestPath() const noexcept { return manifest_path_; }
  const std::string& classId() const noexcept { return class_id_; }
  const std::string& baseClass() const noexcept { return base_class_; }
  std::uint32_t apiVersion() const noexcept { return api_version_; }
  const std::vector<std::string>& capabilities() const noexcept {
    return capabilities_;
  }
  const std::map<std::string, ParameterSchema>& parameters() const noexcept {
    return parameters_;
  }

 private:
  std::string manifest_path_;
  std::string class_id_;
  std::string base_class_;
  std::uint32_t api_version_;
  std::vector<std::string> capabilities_;
  std::map<std::string, ParameterSchema> parameters_;
};

Result<PluginMetadata> parsePluginMetadata(
    const std::string& manifest_path,
    const std::string& expected_base_class = {});

Result<std::vector<PluginMetadata>> parsePluginCatalog(
    const std::vector<std::string>& manifest_paths);

Result<ParameterMap> validatePluginParameters(
    const PluginMetadata& metadata, const ParameterMap& supplied);

}  // namespace zkyd::plugin_loader
