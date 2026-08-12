#pragma once

#include <map>
#include <rclcpp/parameter.hpp>
#include <string>

#include "zkyd_mola/core/parameters.hpp"
#include "zkyd_mola/core/status.hpp"

namespace zkyd::slam_node {

inline Result<ParameterValue> toCoreParameter(
    const rclcpp::Parameter& parameter) {
  try {
    switch (parameter.get_type()) {
      case rclcpp::ParameterType::PARAMETER_BOOL:
        return Result<ParameterValue>::success(parameter.as_bool());
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        return Result<ParameterValue>::success(parameter.as_int());
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        return Result<ParameterValue>::success(parameter.as_double());
      case rclcpp::ParameterType::PARAMETER_STRING:
        return Result<ParameterValue>::success(parameter.as_string());
      case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
        return Result<ParameterValue>::success(parameter.as_integer_array());
      case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
        return Result<ParameterValue>::success(parameter.as_double_array());
      case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
        return Result<ParameterValue>::success(parameter.as_string_array());
      default:
        break;
    }
  } catch (const std::exception& exception) {
    return Result<ParameterValue>::failure(
        Status::error(ErrorCode::InvalidConfig, parameter.get_name(),
                      "convertParameter", exception.what()));
  }

  return Result<ParameterValue>::failure(
      Status::error(ErrorCode::InvalidConfig, parameter.get_name(),
                    "convertParameter", "unsupported ROS parameter type"));
}

inline Result<ParameterMap> toCoreParameters(
    const std::map<std::string, rclcpp::Parameter>& parameters) {
  ParameterMap converted;
  for (const auto& [name, parameter] : parameters) {
    auto value = toCoreParameter(parameter);
    if (!value.ok()) return Result<ParameterMap>::failure(value.status);
    converted.emplace(name, std::move(*value.value));
  }
  return Result<ParameterMap>::success(std::move(converted));
}

}  // namespace zkyd::slam_node
