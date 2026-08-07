#include <gtest/gtest.h>
#include "slam_core/engine.hpp"
#include <fstream>
#include <cstdio>

using namespace zkyd;

#ifndef ZKYD_SOURCE_DIR
#error "ZKYD_SOURCE_DIR 编译宏缺失（slam_tests/CMakeLists.txt 应定义）"
#endif

namespace {
std::string writeTempYaml(const std::string& content) {
  static int n = 0;
  const std::string path = "/tmp/zkyd_engine_test_" + std::to_string(n++) + ".yaml";
  std::ofstream f(path);
  f << content;
  return path;
}

// 顺序发射指定时间戳 LMR 的测试模块
class SeqOdom : public OdometryModule {
 public:
  void configure(const YAML::Node& cfg) override {
    for (const auto& v : cfg["timestamps"]) ts_.push_back(v.as<double>());
  }
  void start() override {}
  void stop() override {}
  std::string name() const override { return "seq_odom"; }
  void feedSensors(const SensorData&) override {
    if (idx_ < ts_.size()) {
      LMR lmr;
      lmr.pose.timestamp = ts_[idx_++];
      lmr.pose.t = Eigen::Vector3d(double(idx_), 0, 0);
      lmr.cloud.points = {{1.f, 1.f, 1.f, 0.f}};
      emitLmr(lmr);
    }
  }
  std::vector<double> ts_;
  size_t idx_ = 0;
};

// 第一次调用抛异常、之后正常的模块（故障隔离测试）
class FlakyOdom : public OdometryModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "flaky_odom"; }
  void feedSensors(const SensorData&) override {
    if (!thrown_) {
      thrown_ = true;
      throw std::runtime_error("boom");
    }
    LMR lmr;
    lmr.pose.timestamp = t_++;
    lmr.cloud.points = {{1.f, 1.f, 1.f, 0.f}};
    emitLmr(lmr);
  }
  bool thrown_ = false;
  double t_ = 0.0;
};
}  // namespace

TEST(Engine, LoadsConfigAndWiresModules) {
  Engine engine;
  ASSERT_TRUE(engine.loadConfig(std::string(ZKYD_SOURCE_DIR) + "config/demo_synthetic.yaml"));
  engine.start();
  for (int i = 0; i < 5; ++i) engine.feedSensor(SensorData{});
  engine.stop();
  EXPECT_GT(engine.processedLmrs().size(), 0u);
  EXPECT_GT(engine.optimizedTrajectory().poses.size(), 0u);
}

TEST(Engine, SortsOutOfOrderTimestamps) {
  Engine::registerModule("seq_odom", []() { return std::make_unique<SeqOdom>(); });
  Engine engine;
  const std::string yaml = R"(
engine:
  odometry: seq_odom
  relocalization: scancontext_reloc
  backend: gtsam_backend
  global_map: dummy_map
modules:
  seq_odom:
    timestamps: [0.1, 3.0, 2.0, 1.5]
  scancontext_reloc:
    score_threshold: 0.7
    min_ts_gap: 1000.0
    min_query_interval: 1000.0
  gtsam_backend:
    optimize_every_n: 2
)";
  const std::string path = writeTempYaml(yaml);
  ASSERT_TRUE(engine.loadConfig(path));
  std::remove(path.c_str());
  engine.start();
  for (int i = 0; i < 4; ++i) engine.feedSensor(SensorData{});
  engine.stop();

  const auto& lmrs = engine.processedLmrs();
  ASSERT_EQ(lmrs.size(), 4u);
  for (size_t i = 1; i < lmrs.size(); ++i) {
    EXPECT_LT(lmrs[i - 1].pose.timestamp, lmrs[i].pose.timestamp);
  }
  EXPECT_DOUBLE_EQ(lmrs[0].pose.timestamp, 0.1);
  EXPECT_DOUBLE_EQ(lmrs[3].pose.timestamp, 3.0);
}

TEST(Engine, IsolatesModuleFailures) {
  Engine::registerModule("flaky_odom", []() { return std::make_unique<FlakyOdom>(); });
  Engine engine;
  const std::string yaml = R"(
engine:
  odometry: flaky_odom
  relocalization: scancontext_reloc
  backend: gtsam_backend
  global_map: dummy_map
modules:
  flaky_odom: {}
  scancontext_reloc:
    score_threshold: 0.99
    min_query_interval: 1000.0
  gtsam_backend:
    optimize_every_n: 2
)";
  const std::string path = writeTempYaml(yaml);
  ASSERT_TRUE(engine.loadConfig(path));
  std::remove(path.c_str());
  engine.start();

  engine.feedSensor(SensorData{});  // 第 1 次抛异常 → 引擎应捕获并标记降级
  EXPECT_TRUE(engine.degraded(int(ModuleKind::ODOMETRY)));
  engine.feedSensor(SensorData{});  // 第 2 次正常 → 数据流恢复
  EXPECT_GT(engine.processedLmrs().size(), 0u);
  EXPECT_FALSE(engine.degraded(int(ModuleKind::BACKEND)));
  engine.stop();
}
