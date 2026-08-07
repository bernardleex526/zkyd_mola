#pragma once
#include "slam_core/module.hpp"
#include <random>

namespace zkyd {

// 合成里程计：正方形轨迹 + 末尾原地重访；噪声确定性（固定种子）
class DummyOdom : public OdometryModule {
 public:
  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "dummy_odom"; }
  void feedSensors(const SensorData&) override;

  const Trajectory& odomTrajectory() const { return odom_traj_; }
  const Trajectory& truthTrajectory() const { return truth_traj_; }

 private:
  PointCloud makeCloud(const Pose3D& pose) const;  // 位置网格相关"场景"
  void emitNext();

  double side_ = 10.0;
  double dt_ = 0.1;
  int steps_per_side_ = 25;
  int n_loop_frames_ = 20;
  double odom_noise_std_ = 0.08;
  unsigned seed_ = 42;

  int frame_ = 0;
  double ts_ = 0.0;
  Pose3D cur_pose_;
  Pose3D truth_pose_;
  Trajectory odom_traj_;
  Trajectory truth_traj_;
  std::mt19937 gen_;
};

}  // namespace zkyd
