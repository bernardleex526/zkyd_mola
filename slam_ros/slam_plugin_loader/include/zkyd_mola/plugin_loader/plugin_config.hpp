#pragma once

#include <string>

#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"

namespace zkyd::plugin_loader {

Result<PluginAssembly> loadPluginAssemblyConfig(const std::string& config_path);

}  // namespace zkyd::plugin_loader
