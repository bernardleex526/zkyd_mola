#pragma once
#include "slam_core/module.hpp"
#include <array>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace zkyd {

enum class ModuleKind { ODOMETRY = 0, RELOCALIZATION = 1, BACKEND = 2, GLOBAL_MAP = 3 };

class Engine {
 public:
  using ModuleFactory = std::function<std::unique_ptr<Module>()>;

  static void registerModule(const std::string& name, ModuleFactory factory);

  Engine();
  ~Engine();

  bool loadConfig(const std::string& yaml_path);
  void start();
  void stop();
  void feedSensor(const SensorData& sd);

  bool degraded(int kind) const;
  size_t loopCount() const { return loop_count_; }
  const Trajectory& rawTrajectory() const { return raw_traj_; }
  const Trajectory& optimizedTrajectory() const { return opt_traj_; }
  const std::vector<LMR>& processedLmrs() const { return processed_lmrs_; }
  void setResultCallback(std::function<void(const Trajectory&)> cb) {
    result_cb_ = std::move(cb);
  }

 private:
  void onLmr(const LMR& lmr);
  void onConstraint(const RelativeConstraint& c);
  void onTrajectory(const Trajectory& t);

  std::unique_ptr<OdometryModule> odom_;
  std::unique_ptr<RelocalizationModule> reloc_;
  std::unique_ptr<BackendModule> backend_;
  std::unique_ptr<GlobalMapModule> map_;

  std::vector<LMR> pending_;
  std::vector<LMR> processed_lmrs_;
  std::set<double> processed_ts_;  // 已处理时间戳集合（乱序去重，见 onLmr）
  Trajectory raw_traj_;
  Trajectory opt_traj_;
  size_t loop_count_ = 0;
  int query_every_n_ = 5;
  int frames_since_query_ = 0;
  double last_processed_ts_ = -1.0;
  bool has_prev_ = false;
  Pose3D prev_pose_;
  std::array<bool, 4> degraded_{false, false, false, false};
  std::function<void(const Trajectory&)> result_cb_;
};

}  // namespace zkyd
