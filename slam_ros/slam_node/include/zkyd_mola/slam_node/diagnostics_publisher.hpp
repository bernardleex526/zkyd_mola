#pragma once

#include <cstdint>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/msg/system_status.hpp>
#include <string>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/engine/outputs.hpp"
#include "zkyd_mola/slam_node/ros_conversions.hpp"

namespace zkyd::slam_node {

struct PluginClassIds {
  std::string source;
  std::string detector;
  std::string registration;
  std::string backend;
  std::string global_map;
  std::string projection;
};

struct DiagnosticsInput {
  std::uint8_t mode = slam_interfaces::msg::SystemStatus::MODE_MAPPING;
  std::uint8_t lifecycle_state = 0;
  FrameNames frames;
  EngineOutputSnapshot snapshot;
  PluginClassIds plugin_class_ids;
  ModuleHealth source_health;
  bool tf_available = false;
  std::int64_t tf_age_ms = -1;
};

class DiagnosticsPublisher {
 public:
  explicit DiagnosticsPublisher(rclcpp_lifecycle::LifecycleNode& node);

  Status activate();
  Status deactivate();
  Status publish(const DiagnosticsInput& input,
                 const rclcpp::Time& publication_time);
  bool active() const noexcept { return active_; }

 private:
  rclcpp_lifecycle::LifecyclePublisher<
      diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp_lifecycle::LifecyclePublisher<
      slam_interfaces::msg::SystemStatus>::SharedPtr status_;
  bool active_ = false;
};

}  // namespace zkyd::slam_node
