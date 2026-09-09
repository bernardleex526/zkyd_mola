#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <slam_interfaces/srv/get_provider_info.hpp>
#include <slam_interfaces/srv/load_map.hpp>
#include <slam_interfaces/srv/reset_session.hpp>
#include <slam_interfaces/msg/provider_localization_pose_v1.hpp>
#include <slam_interfaces/srv/save_map.hpp>
#include <slam_interfaces/srv/set_initial_pose.hpp>
#include <string>
#include <utility>
#include <vector>

#include "zkyd_mola/engine/engine.hpp"
#include "zkyd_mola/plugin_loader/plugin_set_loader.hpp"
#include "zkyd_mola/slam_node/diagnostics_publisher.hpp"
#include "zkyd_mola/slam_node/health_snapshot.hpp"
#include "zkyd_mola/slam_node/map_io.hpp"
#include "zkyd_mola/slam_node/output_publishers.hpp"
#include "zkyd_mola/slam_node/provider_contract.hpp"
#include "zkyd_mola/slam_node/ros_conversions.hpp"
#include "zkyd_mola/slam_node/tf_publisher.hpp"

namespace zkyd::slam_node {

class SlamLifecycleNode final : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit SlamLifecycleNode(
      const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~SlamLifecycleNode() noexcept override;

  OperatingMode operatingMode() const noexcept { return operating_mode_; }
  const FrameNames& frameNames() const noexcept { return frame_names_; }

 protected:
  CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_cleanup(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_shutdown(
      const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_error(
      const rclcpp_lifecycle::State& previous_state) override;

 private:
  struct RuntimeConfiguration {
    OperatingMode mode = OperatingMode::Mapping;
    FrameNames frames;
    EngineConfig engine;
    plugin_loader::PluginAssembly plugins;
    std::int64_t optimization_period_ms = 1000;
  };

  Result<RuntimeConfiguration> readRuntimeConfiguration() const;
  Result<ProviderDescription> readProviderDescription() const;
  OperatingMode queryMode();
  CapabilitySnapshot staticCapabilities() const;
  CapabilitySnapshot runtimeCapabilitiesFor(
      const plugin_loader::LoadedPluginSet& plugins,
      bool localization_channel_available = false) const;
  Result<plugin_loader::PluginLoadSpec> readPluginSpec(
      const std::string& role) const;
  Result<std::string> resolveManifestPath(const std::string& value) const;
  rcl_interfaces::msg::SetParametersResult validateParameterChange(
      const std::vector<rclcpp::Parameter>& parameters);
  Status teardownRuntime(bool stop_active) noexcept;
  void handleGetProviderInfo(
      const slam_interfaces::srv::GetProviderInfo::Request::SharedPtr request,
      slam_interfaces::srv::GetProviderInfo::Response::SharedPtr
          response) noexcept;
  void handleSaveMap(
      const slam_interfaces::srv::SaveMap::Request::SharedPtr request,
      slam_interfaces::srv::SaveMap::Response::SharedPtr response) noexcept;
  void handleLoadMap(
      const slam_interfaces::srv::LoadMap::Request::SharedPtr request,
      slam_interfaces::srv::LoadMap::Response::SharedPtr response) noexcept;
  void handleSetInitialPose(
      const slam_interfaces::srv::SetInitialPose::Request::SharedPtr request,
      slam_interfaces::srv::SetInitialPose::Response::SharedPtr response) noexcept;
  void handleResetSession(
      const slam_interfaces::srv::ResetSession::Request::SharedPtr request,
      slam_interfaces::srv::ResetSession::Response::SharedPtr
          response) noexcept;
  Result<MapArchive> archiveForPersistence() const;
  EngineOutputSnapshot publicationSnapshot() const;
  void acceptFrame(LocalMapFrame frame) noexcept;
  // Source plugin continuous canonical odometry -> odom->base_link TF.
  // The source only invokes this while active and with legal, strictly
  // increasing timestamps; TfPublisher re-checks both before broadcasting.
  void acceptOdometry(const nav_msgs::msg::Odometry& odometry) noexcept;
  void acceptLocalization(
      const slam_interfaces::msg::ProviderLocalizationPoseV1& localization) noexcept;
  void publishRuntimeOutputs(bool allow_optimization) noexcept;
  DiagnosticsInput diagnosticsInput(const EngineOutputSnapshot& snapshot,
                                    const rclcpp::Time& now) noexcept;
  // Fills the shared health facts (lifecycle state, source plugin health,
  // TF availability) that both the diagnostics path and /slam/provider_info
  // fold through computeHealthSnapshot, so the exits can never disagree.
  void collectHealthInput(HealthSnapshotInput& input,
                          const EngineOutputSnapshot& snapshot) noexcept;
  void logFailure(const Status& status, const char* transition) const;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_callback_;
  rclcpp::Service<slam_interfaces::srv::GetProviderInfo>::SharedPtr
      provider_info_service_;
  rclcpp::Service<slam_interfaces::srv::SaveMap>::SharedPtr save_map_service_;
  rclcpp::Service<slam_interfaces::srv::LoadMap>::SharedPtr load_map_service_;
  rclcpp::Service<slam_interfaces::srv::ResetSession>::SharedPtr
      reset_session_service_;
  rclcpp::Service<slam_interfaces::srv::SetInitialPose>::SharedPtr
      set_initial_pose_service_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_publisher_;
  std::unique_ptr<Engine> engine_;
  std::optional<plugin_loader::LoadedPluginSet> loaded_plugins_;
  std::unique_ptr<OutputPublishers> output_publishers_;
  std::unique_ptr<TfPublisher> tf_publisher_;
  std::unique_ptr<DiagnosticsPublisher> diagnostics_publisher_;
  rclcpp::TimerBase::SharedPtr output_timer_;
  PluginClassIds plugin_class_ids_;
  std::vector<std::pair<std::string, std::string>> parameter_summary_;
  std::optional<MapArchive> loaded_map_archive_;
  CapabilitySnapshot capability_snapshot_;
  OperatingMode operating_mode_ = OperatingMode::Mapping;
  FrameNames frame_names_;
  Pose3D source_to_base_;
  std::chrono::milliseconds optimization_period_{1000};
  std::chrono::steady_clock::time_point last_optimization_;
  std::atomic<bool> accepting_frames_{false};
  bool source_active_ = false;
  // True only when the loaded source accepted setOdometryCallback during
  // configure; teardown then clears the callback so a source that reports
  // the channel as unsupported is never asked to clear it.
  bool odometry_callback_attached_ = false;
  bool localization_callback_attached_ = false;
  bool initial_pose_set_ = false;
  std::uint64_t accepted_localization_poses_ = 0;
};

}  // namespace zkyd::slam_node
