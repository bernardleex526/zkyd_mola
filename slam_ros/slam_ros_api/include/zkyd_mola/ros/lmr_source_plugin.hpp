#pragma once

#include "zkyd_mola/core/plugin.hpp"

#include <functional>

namespace rclcpp_lifecycle {
class LifecycleNode;
}

namespace zkyd {

class LmrSourcePlugin : public PluginBase {
 public:
  using FrameCallback = std::function<void(LocalMapFrame)>;

  virtual Status attachNode(rclcpp_lifecycle::LifecycleNode& node) = 0;
  virtual Status detachNode() = 0;
  virtual Status setFrameCallback(FrameCallback callback) = 0;
  virtual Pose3D baseToCloud() const = 0;
};

}  // namespace zkyd
