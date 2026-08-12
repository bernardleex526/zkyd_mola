#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <functional>

namespace zkyd {

class LmrSourcePlugin : public PluginBase {
 public:
  using FrameCallback = std::function<void(LocalMapFrame)>;

  virtual Status setFrameCallback(FrameCallback callback) = 0;
};

}  // namespace zkyd
