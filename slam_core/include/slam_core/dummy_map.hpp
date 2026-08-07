#pragma once
#include "slam_core/module.hpp"

namespace zkyd {

// 演示/测试用全局地图：体素下采样累加点云
class DummyGlobalMap : public GlobalMapModule {
 public:
  void configure(const YAML::Node&) override {}
  void start() override {}
  void stop() override {}
  std::string name() const override { return "dummy_map"; }
  void update(const Trajectory& traj, const std::vector<LMR>& lmrs) override;

  size_t cloudSize() const { return cloud_.points.size(); }
  const Trajectory& lastTrajectory() const { return last_traj_; }

 private:
  PointCloud cloud_;
  Trajectory last_traj_;
};

}  // namespace zkyd
