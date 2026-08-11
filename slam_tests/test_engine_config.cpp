#include <gtest/gtest.h>

#include "zkyd_mola/engine/engine_config.hpp"

#include <cstdio>
#include <fstream>
#include <string>

using namespace zkyd;

namespace {

std::string writeConfig(const std::string& content) {
  static int sequence = 0;
  const std::string path =
      "/tmp/zkyd_engine_config_" + std::to_string(sequence++) + ".yaml";
  std::ofstream stream(path);
  stream << content;
  return path;
}

}  // namespace

TEST(EngineConfig, LoadsValidatedSchedulerSettings) {
  const std::string path = writeConfig(R"(
engine:
  max_lateness_ms: 250
  loop_queue_capacity: 8
  backend_queue_capacity: 16
  map_queue_capacity: 4
  plugin_deadline_ms: 500
)");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  ASSERT_TRUE(result.ok());
  EXPECT_EQ(result.value->max_lateness_ns, 250'000'000);
  EXPECT_EQ(result.value->loop_queue_capacity, 8u);
  EXPECT_EQ(result.value->backend_queue_capacity, 16u);
  EXPECT_EQ(result.value->map_queue_capacity, 4u);
  EXPECT_EQ(result.value->plugin_deadline_ms, 500);
}

TEST(EngineConfig, RejectsMalformedYaml) {
  const std::string path = writeConfig("engine: [unterminated");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
  EXPECT_EQ(result.status.operation, "loadEngineConfig");
}

TEST(EngineConfig, RejectsWrongScalarType) {
  const std::string path = writeConfig(R"(
engine:
  max_lateness_ms: not-a-number
)");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
}

TEST(EngineConfig, RejectsNegativeOrZeroLimits) {
  const std::string path = writeConfig(R"(
engine:
  max_lateness_ms: -1
  loop_queue_capacity: 0
)");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
}

TEST(EngineConfig, RejectsMissingEngineSection) {
  const std::string path = writeConfig("other: 1\n");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
}

TEST(EngineConfig, RejectsNegativeNanosecondConversionOverflow) {
  const std::string path = writeConfig(R"(
engine:
  max_lateness_ms: -9223372036854775808
)");

  const Result<EngineConfig> result = loadEngineConfig(path);
  std::remove(path.c_str());

  EXPECT_FALSE(result.ok());
  EXPECT_EQ(result.status.code, ErrorCode::InvalidConfig);
}
