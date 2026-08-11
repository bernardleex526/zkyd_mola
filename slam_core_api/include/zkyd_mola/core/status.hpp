#pragma once

#include <optional>
#include <string>
#include <utility>

namespace zkyd {

enum class ErrorCode {
  Ok,
  InvalidState,
  InvalidConfig,
  InvalidData,
  PluginNotFound,
  PluginApiMismatch,
  QueueFull,
  Timeout,
  DependencyFailure,
  InternalError,
};

struct Status {
  ErrorCode code = ErrorCode::Ok;
  std::string module_instance;
  std::string operation;
  std::string message;

  bool isOk() const noexcept { return code == ErrorCode::Ok; }

  static Status okStatus() { return {}; }

  static Status error(ErrorCode error_code, std::string module,
                      std::string operation_name, std::string detail) {
    return {error_code, std::move(module), std::move(operation_name),
            std::move(detail)};
  }
};

template <typename T>
struct Result {
  Status status;
  std::optional<T> value;

  bool ok() const noexcept { return status.isOk() && value.has_value(); }

  static Result success(T result_value) {
    return {Status::okStatus(), std::move(result_value)};
  }

  static Result failure(Status error_status) {
    return {std::move(error_status), std::nullopt};
  }
};

}  // namespace zkyd
