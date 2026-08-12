#pragma once

#include <algorithm>
#include <exception>
#include <memory>
#include <pluginlib/class_loader.hpp>
#include <string>
#include <vector>

#include "zkyd_mola/core/plugin.hpp"
#include "zkyd_mola/core/status.hpp"
#include "zkyd_mola/ros/lmr_source_plugin.hpp"

namespace zkyd::plugin_loader {

// All pluginlib catalog resources live at the ROS boundary. The algorithm
// interfaces themselves remain ROS-independent in slam_core_api.
inline constexpr char kPluginInterfacePackage[] = "slam_ros_api";
inline constexpr char kLmrSourceBaseClass[] = "zkyd::LmrSourcePlugin";
inline constexpr char kLoopDetectorBaseClass[] = "zkyd::LoopDetectorPlugin";
inline constexpr char kRegistrationBaseClass[] = "zkyd::RegistrationPlugin";
inline constexpr char kBackendBaseClass[] = "zkyd::BackendPlugin";
inline constexpr char kGlobalMapBaseClass[] = "zkyd::GlobalMapPlugin";
inline constexpr char kMapProjectionBaseClass[] = "zkyd::MapProjectionPlugin";

template <typename Base, const char* PackageName, const char* BaseClassName>
class TypedPluginLoader {
 public:
  using PluginType = Base;

  TypedPluginLoader()
      : loader_(std::make_unique<pluginlib::ClassLoader<Base>>(
            PackageName, BaseClassName)) {}

  TypedPluginLoader(const TypedPluginLoader&) = delete;
  TypedPluginLoader& operator=(const TypedPluginLoader&) = delete;
  TypedPluginLoader(TypedPluginLoader&&) = delete;
  TypedPluginLoader& operator=(TypedPluginLoader&&) = delete;

  Result<std::vector<std::string>> discover() const {
    try {
      auto classes = loader_->getDeclaredClasses();
      std::sort(classes.begin(), classes.end());
      return Result<std::vector<std::string>>::success(std::move(classes));
    } catch (const std::exception& exception) {
      return Result<std::vector<std::string>>::failure(
          Status::error(ErrorCode::DependencyFailure, BaseClassName, "discover",
                        exception.what()));
    }
  }

  Result<std::shared_ptr<Base>> create(const std::string& class_id,
                                       const std::string& instance_name) {
    try {
      const auto declared = loader_->getDeclaredClasses();
      if (std::find(declared.begin(), declared.end(), class_id) ==
          declared.end()) {
        return Result<std::shared_ptr<Base>>::failure(
            Status::error(ErrorCode::PluginNotFound, instance_name, "create",
                          "plugin class is not declared for base " +
                              std::string{BaseClassName} + ": " + class_id));
      }

      auto plugin = loader_->createSharedInstance(class_id);
      if (!plugin) {
        return Result<std::shared_ptr<Base>>::failure(Status::error(
            ErrorCode::DependencyFailure, instance_name, "create",
            "pluginlib returned a null instance for " + class_id));
      }
      if (plugin->apiVersion() != kPluginApiVersion) {
        return Result<std::shared_ptr<Base>>::failure(
            Status::error(ErrorCode::PluginApiMismatch, instance_name, "create",
                          "plugin API version mismatch for " + class_id));
      }
      return Result<std::shared_ptr<Base>>::success(std::move(plugin));
    } catch (const std::exception& exception) {
      return Result<std::shared_ptr<Base>>::failure(
          Status::error(ErrorCode::DependencyFailure, instance_name, "create",
                        exception.what()));
    }
  }

 private:
  std::unique_ptr<pluginlib::ClassLoader<Base>> loader_;
};

using SourcePluginLoader =
    TypedPluginLoader<LmrSourcePlugin, kPluginInterfacePackage,
                      kLmrSourceBaseClass>;
using LoopDetectorPluginLoader =
    TypedPluginLoader<LoopDetectorPlugin, kPluginInterfacePackage,
                      kLoopDetectorBaseClass>;
using RegistrationPluginLoader =
    TypedPluginLoader<RegistrationPlugin, kPluginInterfacePackage,
                      kRegistrationBaseClass>;
using BackendPluginLoader =
    TypedPluginLoader<BackendPlugin, kPluginInterfacePackage,
                      kBackendBaseClass>;
using GlobalMapPluginLoader =
    TypedPluginLoader<GlobalMapPlugin, kPluginInterfacePackage,
                      kGlobalMapBaseClass>;
using MapProjectionPluginLoader =
    TypedPluginLoader<MapProjectionPlugin, kPluginInterfacePackage,
                      kMapProjectionBaseClass>;

}  // namespace zkyd::plugin_loader
