#include <exception>
#include <memory>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "zkyd_mola/slam_node/slam_lifecycle_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto options = rclcpp::NodeOptions{};
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<zkyd::slam_node::SlamLifecycleNode>(options);
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin();
    executor.remove_node(node->get_node_base_interface());
    node.reset();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& exception) {
    RCLCPP_FATAL(rclcpp::get_logger("slam_node"), "fatal exception: %s",
                 exception.what());
  } catch (...) {
    RCLCPP_FATAL(rclcpp::get_logger("slam_node"), "fatal unknown exception");
  }
  rclcpp::shutdown();
  return 1;
}
