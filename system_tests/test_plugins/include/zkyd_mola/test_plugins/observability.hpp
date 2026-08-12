#pragma once

#include <string>
#include <vector>

namespace zkyd::test_plugins {

int livePluginCount() noexcept;
void resetLifecycleEvents();
std::vector<std::string> lifecycleEvents();

}  // namespace zkyd::test_plugins
