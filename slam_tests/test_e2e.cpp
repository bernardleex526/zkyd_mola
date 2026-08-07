#include <gtest/gtest.h>
#include "slam_core/engine.hpp"

using namespace zkyd;

TEST(E2E, LoopClosureCorrectsDrift) {
  Engine engine;
  ASSERT_TRUE(engine.loadConfig(std::string(ZKYD_SOURCE_DIR) + "config/demo_synthetic.yaml"));
  engine.start();

  const int total = 4 * 25 + 20;  // 4 边 × 25 步 + 20 重访帧
  for (int i = 0; i < total; ++i) engine.feedSensor(SensorData{});
  engine.stop();

  // 纯里程计末帧误差（真值终点 = 起点 (0,0,0)）
  const auto& raw = engine.rawTrajectory();
  ASSERT_FALSE(raw.poses.empty());
  double raw_err = raw.poses.back().t.norm();

  // 优化后末帧误差
  const auto& opt = engine.optimizedTrajectory();
  ASSERT_FALSE(opt.poses.empty());
  double opt_err = opt.poses.back().t.norm();

  EXPECT_GT(raw_err, 0.5);          // 无回环时漂移明显
  EXPECT_LT(opt_err, 0.3);          // 回环后收敛
  EXPECT_GT(engine.loopCount(), 0u);  // 回环约束确实产生并被后端接收
}
