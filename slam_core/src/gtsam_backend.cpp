#include "slam_core/gtsam_backend.hpp"
#include <gtsam/base/Matrix.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <algorithm>
#include <map>

namespace zkyd {

namespace {
gtsam::Pose3 toGtsamPose(const Pose3D& p) {
  return gtsam::Pose3(gtsam::Rot3(p.q), gtsam::Point3(p.t.x(), p.t.y(), p.t.z()));
}

Pose3D fromGtsamPose(const gtsam::Pose3& p, double ts) {
  Pose3D r;
  r.q = Eigen::Quaterniond(p.rotation().toQuaternion());
  r.t = Eigen::Vector3d(p.translation().x(), p.translation().y(), p.translation().z());
  r.timestamp = ts;
  return r;
}

gtsam::Matrix toGtsamInfo(const Eigen::Matrix<double, 6, 6>& info) {
  gtsam::Matrix m(6, 6);
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j < 6; ++j) m(i, j) = info(i, j);
  return m;
}
}  // namespace

struct GtsamBackendImpl {
  gtsam::NonlinearFactorGraph graph;
  gtsam::Values initial;
  std::map<double, int> keyByTs;
  std::map<int, double> tsByKey;
  int maxBeforeOpt = 10;
  int pending = 0;
  size_t graphSize = 0;
};

GtsamBackend::GtsamBackend() : impl_(std::make_unique<GtsamBackendImpl>()) {}
GtsamBackend::~GtsamBackend() = default;

void GtsamBackend::configure(const YAML::Node& cfg) {
  if (cfg["optimize_every_n"]) impl_->maxBeforeOpt = cfg["optimize_every_n"].as<int>();
}

void GtsamBackend::start() {
  impl_->graph = gtsam::NonlinearFactorGraph();
  impl_->initial = gtsam::Values();
  impl_->keyByTs.clear();
  impl_->tsByKey.clear();
  impl_->pending = 0;
  impl_->graphSize = 0;
}

void GtsamBackend::stop() {}

int GtsamBackend::keyOf(double ts) {
  auto it = impl_->keyByTs.find(ts);
  if (it != impl_->keyByTs.end()) return it->second;
  const int k = static_cast<int>(impl_->keyByTs.size());
  impl_->keyByTs[ts] = k;
  impl_->tsByKey[k] = ts;
  impl_->initial.insert(k, gtsam::Pose3());
  if (k == 0) {  // 首帧强先验，消解全局自由度
    impl_->graph.addPrior(k, gtsam::Pose3(),
                          gtsam::noiseModel::Gaussian::Information(gtsam::I_6x6 * 1e6));
    impl_->graphSize++;
  }
  return k;
}

void GtsamBackend::addConstraint(const RelativeConstraint& c) {
  const bool ktNew = impl_->keyByTs.count(c.ts_to) == 0;
  const int kf = keyOf(c.ts_from);
  const int kt = keyOf(c.ts_to);
  // 死推算增量初始化：新 key 以 kf ⊕ delta 起步。
  // 原因：全 identity 初值下，若相邻测量完全相同（如匀速圆周），
  // BetweenFactor 在 identity 处 J2 = -J1 且各残差 r_i 相等，
  // 内部 key 的梯度 (-J1^T r_i - J2^T r_{i-1}) 精确抵消为零；
  // 端点仅 key 40 有非零梯度（来自因子 39→40），但其步长被回环
  // info-100 的 Hessian 块（H_40,40 ≈ 101I，实测单步仅 ~1.6cm）与
  // LM 阻尼压制，链条无法内传，GN/LM/Dogleg 均停滞（实测 cost 49.9，真解 0.0015）。
  if (ktNew) {
    if (c.type == ConstraintType::PRIOR) {
      impl_->initial.update(kt, toGtsamPose(c.delta));
    } else {
      impl_->initial.update(kt, impl_->initial.at<gtsam::Pose3>(kf) * toGtsamPose(c.delta));
    }
  }
  auto noise = gtsam::noiseModel::Gaussian::Information(
      toGtsamInfo((c.info + c.info.transpose()) * 0.5));  // 对称化防御
  if (c.type == ConstraintType::PRIOR) {
    impl_->graph.addPrior(kt, toGtsamPose(c.delta), noise);
  } else {
    impl_->graph.add(gtsam::BetweenFactor<gtsam::Pose3>(kf, kt, toGtsamPose(c.delta), noise));
  }
  impl_->graphSize = impl_->graph.size();
  if (++impl_->pending >= impl_->maxBeforeOpt) optimize();
}

void GtsamBackend::optimize() {
  if (impl_->graph.size() == 0) return;
  gtsam::LevenbergMarquardtOptimizer opt(impl_->graph, impl_->initial);
  impl_->initial = opt.optimize();
  impl_->pending = 0;

  Trajectory traj;
  traj.poses.reserve(impl_->tsByKey.size());
  for (const auto& [k, ts] : impl_->tsByKey) {
    traj.poses.push_back(fromGtsamPose(impl_->initial.at<gtsam::Pose3>(k), ts));
  }
  std::sort(traj.poses.begin(), traj.poses.end(),
            [](const Pose3D& a, const Pose3D& b) { return a.timestamp < b.timestamp; });
  emitTrajectory(traj);
}

size_t GtsamBackend::graphSize() const { return impl_->graphSize; }
size_t GtsamBackend::keyCount() const { return impl_->keyByTs.size(); }

}  // namespace zkyd
