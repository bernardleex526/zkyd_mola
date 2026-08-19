#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "zkyd_mola/fastlio2_adapter/fastlio2_provider_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    // Default the provider under /slam/providers/fastlio2; a launch file
    // can override the namespace with a __ns remap.
    std::vector<std::string> arguments = options.arguments();
    bool has_namespace = false;
    for (const std::string& argument : arguments) {
      if (argument.rfind("__ns:=", 0) == 0) {
        has_namespace = true;
        break;
      }
    }
    if (!has_namespace) {
      arguments.push_back("--ros-args");
      arguments.push_back("-r");
      arguments.push_back("__ns:=/slam/providers/fastlio2");
      options.arguments(arguments);
    }
    auto node =
        std::make_shared<zkyd::fastlio2_adapter::FastLio2ProviderNode>(
            options);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& exception) {
    RCLCPP_FATAL(rclcpp::get_logger("fastlio2_provider"),
                 "fatal exception: %s", exception.what());
  } catch (...) {
    RCLCPP_FATAL(rclcpp::get_logger("fastlio2_provider"),
                 "fatal unknown exception");
  }
  rclcpp::shutdown();
  return 1;
}
