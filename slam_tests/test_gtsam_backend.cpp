#include <gtest/gtest.h>
#include "slam_core/gtsam_backend.hpp"
#include <algorithm>
#include <cmath>

using namespace zkyd;

namespace {
// 真值轨迹：绕 Z 轴旋转的圆（半径 10m，40 步每步 9°），终点回到起点
struct Circle {
  static constexpr int N = 40;
  static constexpr double RADIUS = 10.0;

  static Eigen::Isometry3d truthPose(int i) {
    const double th = 2.0 * M_PI * i / N;
    Eigen::Isometry3d p = Eigen::Isometry3d::Identity();
    p.translation() = Eigen::Vector3d(RADIUS * std::cos(th), RADIUS * std::sin(th), 0.0);
    p.linear() = Eigen::AngleAxisd(th, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
  }
  static Eigen::Isometry3d stepDelta(int i) {  // i → i+1 真值相对
    return truthPose(i).inverse() * truthPose(i + 1);
  }
};
}  // namespace

TEST(GtsamBackend, LoopClosureCorrectsDrift) {
  GtsamBackend backend;
  YAML::Node cfg;
  cfg["optimize_every_n"] = 100000;  // 关闭自动优化，手动触发
  backend.configure(cfg);
  backend.start();

  Trajectory optimized;
  backend.setTrajectoryCallback([&](const Trajectory& t) { optimized = t; });

  Eigen::Isometry3d drifted = Eigen::Isometry3d::Identity();
  const double bias = 0.008727;  // 每步 0.5° 额外旋转 → 40 步累计 20° 漂移
  for (int i = 0; i < Circle::N; ++i) {
    Eigen::Isometry3d trueDelta = Circle::stepDelta(i);
    Eigen::Isometry3d noisyDelta = Eigen::Isometry3d(trueDelta);
    noisyDelta.linear() = Eigen::AngleAxisd(bias, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                          trueDelta.linear();
    drifted = drifted * noisyDelta;

    RelativeConstraint c;
    c.type = ConstraintType::ODOM;
    c.ts_from = double(i);
    c.ts_to = double(i + 1);
    c.delta = Pose3D::fromIsometry(noisyDelta, double(i + 1));
    c.info = Eigen::Matrix<double, 6, 6>::Identity();
    backend.addConstraint(c);
  }

  // 回环：帧 0 ↔ 帧 40，身份相对位姿（真值终点即起点）
  RelativeConstraint loop;
  loop.type = ConstraintType::LOOP;
  loop.ts_from = 0.0;
  loop.ts_to = double(Circle::N);
  loop.delta = Pose3D{};
  loop.info = Eigen::Matrix<double, 6, 6>::Identity() * 100.0;
  backend.addConstraint(loop);

  // 优化前：末帧（帧 40）漂移量应 > 1m（20° × 10m ≈ 3.4m 位置误差）
  Eigen::Isometry3d endDrift = drifted.inverse() * Circle::truthPose(Circle::N);
  EXPECT_GT(endDrift.translation().norm(), 1.0);

  backend.optimize();

  ASSERT_FALSE(optimized.poses.empty());
  EXPECT_EQ(optimized.poses.size(), size_t(Circle::N + 1));
  Pose3D last = optimized.poses.back();
  EXPECT_DOUBLE_EQ(last.timestamp, double(Circle::N));
  // 回环闭合误差须在求解框架内度量：identity 先验把首帧钉在原点，
  // 全局解与真值帧差一个 gauge（真值 X0=(10,0,0)），绝对比较恒差 10m。
  // "末帧回到起点" = |X40 - X0|（求解框架内），回环后 < 10cm。
  Eigen::Vector3d err = last.t - optimized.poses.front().t;
  EXPECT_LT(err.norm(), 0.1);  // 回环后末帧回到起点误差 < 10cm
  // 死推算初始化防护：X1 必须离原点。
  // identity 初值停滞时（零梯度退化）X1 = 0，优化后仍 ≈0，此断言 FAIL；
  // 死推算下 X1 ≈ 1.57m（第一段弦长），优化后仍 ≈1.5m，此断言 PASS。
  // 注：poses 按时间戳升序（key 0 = ts 0 排最前），poses[1] 即 key 1。
  EXPECT_GT(optimized.poses[1].t.norm(), 1.0);
  // 排序行为直接断言（防止 sort 被误删后测试仍通过）
  EXPECT_TRUE(std::is_sorted(optimized.poses.begin(), optimized.poses.end(),
                             [](const Pose3D& a, const Pose3D& b) {
                               return a.timestamp < b.timestamp;
                             }));
  EXPECT_EQ(backend.keyCount(), size_t(Circle::N + 1));
}
