#include "slam_core/dummy_odom.hpp"
#include <cmath>

namespace zkyd {

void DummyOdom::configure(const YAML::Node& cfg) {
  if (cfg["side"]) side_ = cfg["side"].as<double>();
  if (cfg["dt"]) dt_ = cfg["dt"].as<double>();
  if (cfg["steps_per_side"]) steps_per_side_ = cfg["steps_per_side"].as<int>();
  if (cfg["n_loop_frames"]) n_loop_frames_ = cfg["n_loop_frames"].as<int>();
  if (cfg["odom_noise_std"]) odom_noise_std_ = cfg["odom_noise_std"].as<double>();
  if (cfg["seed"]) seed_ = cfg["seed"].as<unsigned>();
}

void DummyOdom::start() {
  gen_.seed(seed_);
  frame_ = 0;
  ts_ = 0.0;
  cur_pose_ = Pose3D{};
  truth_pose_ = Pose3D{};
  odom_traj_.poses.clear();
  truth_traj_.poses.clear();
}

void DummyOdom::stop() {}

// 位置网格相关"场景"：网格单元 → 5 组方位角删减模式之一（mod-5 删减，
// 每组删 (k+res)%5==0 的方位角，保留 12-13 个）。
// 分组依据（探针实测，max_radius=50）：跨模式相似度最大 0.872（res0×res4），
// 同模式 = 1.0；阈值取 0.90 可靠分离。分组原则：同一边的相邻单元共享模式
// （时间间隔 < min_ts_gap=5s 会被回环模块拒绝），跨边单元必为不同模式：
//   (0,0)→0（side1 起点 / side4 收尾 / 重访帧，真实起点邻域）；
//   (1,0)→1, (2,0)→1； (2,1)→2, (2,2)→2； (1,2)→3, (0,2)→3； (0,1)→4；
//   (1,1)→4（e2e 轨迹不经过，任意安全值）。
PointCloud DummyOdom::makeCloud(const Pose3D& pose) const {
  const int ix = int(std::llround(pose.t.x() / 5.0));
  const int iy = int(std::llround(pose.t.y() / 5.0));
  const int cell_id = ix * 3 + iy;  // 0..8
  static const int residue_of[9] = {0, 4, 3, 1, 4, 3, 1, 2, 2};
  const int res = residue_of[cell_id % 9];
  PointCloud c;
  c.timestamp = pose.timestamp;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + res) % 5 == 0) continue;
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

void DummyOdom::emitNext() {
  LMR lmr;
  lmr.pose = cur_pose_;
  lmr.pose.timestamp = ts_;
  lmr.cloud = makeCloud(lmr.pose);
  emitLmr(lmr);
  odom_traj_.poses.push_back(lmr.pose);
  truth_traj_.poses.push_back(truth_pose_);
}

void DummyOdom::feedSensors(const SensorData&) {
  const int total = 4 * steps_per_side_ + n_loop_frames_;
  if (frame_ >= total) return;

  if (frame_ < 4 * steps_per_side_) {
    // 正方形四边：右→上→左→下
    const int side = frame_ / steps_per_side_;
    const int step = frame_ % steps_per_side_;
    const double dirs[4][2] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    const double step_len = side_ / steps_per_side_;
    Eigen::Vector3d delta_t(dirs[side][0] * step_len, dirs[side][1] * step_len, 0.0);
    const double truth_delta = (side == 3 && step == steps_per_side_ - 1)
                                   ? 0.0  // 闭合步回到原点
                                   : step_len;
    (void)truth_delta;

    // 真值
    Eigen::Isometry3d truth_step = Eigen::Isometry3d::Identity();
    truth_step.translation() = delta_t;
    truth_pose_ = Pose3D::fromIsometry(truth_pose_.toIsometry() * truth_step, ts_ + dt_);

    // 噪声里程计
    std::normal_distribution<double> nd(0.0, odom_noise_std_);
    Eigen::Vector3d noisy_t = delta_t + Eigen::Vector3d(nd(gen_), nd(gen_), nd(gen_) * 0.1);
    Eigen::Isometry3d odom_step = Eigen::Isometry3d::Identity();
    odom_step.translation() = noisy_t;
    cur_pose_ = Pose3D::fromIsometry(cur_pose_.toIsometry() * odom_step, ts_ + dt_);
  } else {
    // 重访帧：原地（真值与噪声里程计都保持起点附近）
    std::normal_distribution<double> nd(0.0, odom_noise_std_);
    Eigen::Vector3d noisy_t(nd(gen_), nd(gen_), nd(gen_) * 0.1);
    Eigen::Isometry3d odom_step = Eigen::Isometry3d::Identity();
    odom_step.translation() = noisy_t;
    cur_pose_ = Pose3D::fromIsometry(cur_pose_.toIsometry() * odom_step, ts_ + dt_);
    truth_pose_ = Pose3D::fromIsometry(truth_pose_.toIsometry(), ts_ + dt_);
  }

  ts_ += dt_;
  frame_++;
  emitNext();
}

}  // namespace zkyd
