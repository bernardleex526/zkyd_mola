#pragma once
#include "slam_core/datatypes.hpp"
#include <yaml-cpp/yaml.h>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace zkyd {

struct SensorData {
  double timestamp = 0.0;
  std::optional<PointCloud> cloud;  // IMU 等后续扩展
};

class Module {
 public:
  virtual ~Module() = default;
  virtual void configure(const YAML::Node& cfg) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual std::string name() const = 0;
};

class OdometryModule : public Module {
 public:
  using LmrCallback = std::function<void(const LMR&)>;
  void setLmrCallback(LmrCallback cb) { lmr_cb_ = std::move(cb); }
  virtual void feedSensors(const SensorData&) = 0;

 protected:
  void emitLmr(const LMR& lmr) {
    if (lmr_cb_) lmr_cb_(lmr);
  }

 private:
  LmrCallback lmr_cb_;
};

class RelocalizationModule : public Module {
 public:
  using ConstraintCallback = std::function<void(const RelativeConstraint&)>;
  void setConstraintCallback(ConstraintCallback cb) { cst_cb_ = std::move(cb); }
  virtual void feedLMR(const LMR&) = 0;
  virtual void query(const LMR&) = 0;
  virtual void updateGlobalMap(const PointCloud&) {}

 protected:
  void emitConstraint(const RelativeConstraint& c) {
    if (cst_cb_) cst_cb_(c);
  }

 private:
  ConstraintCallback cst_cb_;
};

class BackendModule : public Module {
 public:
  using TrajectoryCallback = std::function<void(const Trajectory&)>;
  void setTrajectoryCallback(TrajectoryCallback cb) { traj_cb_ = std::move(cb); }
  virtual void addConstraint(const RelativeConstraint&) = 0;
  virtual void optimize() = 0;

 protected:
  void emitTrajectory(const Trajectory& t) {
    if (traj_cb_) traj_cb_(t);
  }

 private:
  TrajectoryCallback traj_cb_;
};

class GlobalMapModule : public Module {
 public:
  virtual void update(const Trajectory&, const std::vector<LMR>&) = 0;
};

}  // namespace zkyd
