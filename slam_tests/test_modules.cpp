#include <gtest/gtest.h>
#include "slam_core/module.hpp"

using namespace zkyd;

namespace {
class FakeOdom : public OdometryModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override { started_ = true; }
  void stop() override { started_ = false; }
  std::string name() const override { return "fake_odom"; }
  void feedSensors(const SensorData&) override { emitLmr(LMR{}); }
  bool started_ = false;
};

class FakeBackend : public BackendModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "fake_backend"; }
  void addConstraint(const RelativeConstraint& c) override { received_.push_back(c); }
  void optimize() override { optimized_++; }
  std::vector<RelativeConstraint> received_;
  int optimized_ = 0;
};
}  // namespace

TEST(ModuleLifecycle, StartStop) {
  FakeOdom m;
  m.start();
  EXPECT_TRUE(m.started_);
  m.stop();
  EXPECT_FALSE(m.started_);
}

TEST(ModuleCallbacks, OdometryEmitsLmr) {
  FakeOdom m;
  int n = 0;
  m.setLmrCallback([&](const LMR&) { n++; });
  m.feedSensors(SensorData{});
  EXPECT_EQ(n, 1);
}

TEST(ModuleCallbacks, BackendReceivesConstraints) {
  FakeBackend b;
  RelativeConstraint c;
  c.type = ConstraintType::LOOP;
  b.addConstraint(c);
  EXPECT_EQ(b.received_.size(), 1u);
  EXPECT_EQ(b.received_[0].type, ConstraintType::LOOP);
  b.optimize();
  EXPECT_EQ(b.optimized_, 1);
}
