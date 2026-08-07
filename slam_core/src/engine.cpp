#include "slam_core/engine.hpp"
#include "slam_core/dummy_map.hpp"
#include "slam_core/dummy_odom.hpp"
#include "slam_core/gtsam_backend.hpp"
#include "slam_core/reloc_scancontext.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <iostream>

namespace zkyd {

namespace {
std::map<std::string, Engine::ModuleFactory>& registry() {
  static std::map<std::string, Engine::ModuleFactory> reg;
  return reg;
}
}  // namespace

void Engine::registerModule(const std::string& name, ModuleFactory factory) {
  registry()[name] = std::move(factory);
}

namespace {
void ensureBuiltins() {
  static bool done = false;
  if (done) return;
  done = true;
  Engine::registerModule("dummy_odom", []() { return std::make_unique<DummyOdom>(); });
  Engine::registerModule("scancontext_reloc", []() { return std::make_unique<ScanContextReloc>(); });
  Engine::registerModule("gtsam_backend", []() { return std::make_unique<GtsamBackend>(); });
  Engine::registerModule("dummy_map", []() { return std::make_unique<DummyGlobalMap>(); });
}
}  // namespace

Engine::Engine() = default;
Engine::~Engine() = default;

bool Engine::loadConfig(const std::string& yaml_path) {
  ensureBuiltins();
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const std::exception& e) {
    std::cerr << "[engine] 配置加载失败: " << e.what() << std::endl;
    return false;
  }
  const auto& eng = root["engine"];
  if (!eng || !eng["odometry"] || !eng["relocalization"] || !eng["backend"] ||
      !eng["global_map"]) {
    std::cerr << "[engine] 配置缺少 engine 段（odometry/relocalization/backend/global_map）"
              << std::endl;
    return false;
  }
  const auto& mods = root["modules"];
  auto make = [&](const std::string& key) -> std::unique_ptr<Module> {
    const std::string name = eng[key].as<std::string>();
    auto it = registry().find(name);
    if (it == registry().end()) {
      std::cerr << "[engine] 未注册模块: " << name << std::endl;
      return nullptr;
    }
    auto m = it->second();
    if (m && mods && mods[name]) m->configure(mods[name]);
    return m;
  };

  // 修正：make 返回 unique_ptr<Module>，需显式向下转型为具体模块类型。
  // 用 dynamic_cast：配置类型错配时（如 odometry: dummy_map）返回 nullptr，
  // 由下方 !odom_ || ... 检查兜底为干净失败（故障隔离主题），而非 static_cast 的 UB。
  odom_.reset(dynamic_cast<OdometryModule*>(make("odometry").release()));
  reloc_.reset(dynamic_cast<RelocalizationModule*>(make("relocalization").release()));
  backend_.reset(dynamic_cast<BackendModule*>(make("backend").release()));
  map_.reset(dynamic_cast<GlobalMapModule*>(make("global_map").release()));
  if (!odom_ || !reloc_ || !backend_ || !map_) return false;

  odom_->setLmrCallback([this](const LMR& l) { onLmr(l); });
  reloc_->setConstraintCallback([this](const RelativeConstraint& c) { onConstraint(c); });
  backend_->setTrajectoryCallback([this](const Trajectory& t) { onTrajectory(t); });
  return true;
}

void Engine::start() {
  try { odom_->start(); } catch (...) { degraded_[0] = true; }
  try { reloc_->start(); } catch (...) { degraded_[1] = true; }
  try { backend_->start(); } catch (...) { degraded_[2] = true; }
  try { map_->start(); } catch (...) { degraded_[3] = true; }
  pending_.clear();
  processed_lmrs_.clear();
  processed_ts_.clear();
  raw_traj_.poses.clear();
  opt_traj_.poses.clear();
  loop_count_ = 0;
  last_processed_ts_ = -1.0;
  has_prev_ = false;
}

void Engine::stop() {
  try { backend_->optimize(); } catch (...) {}
  try { odom_->stop(); } catch (...) {}
  try { reloc_->stop(); } catch (...) {}
  try { backend_->stop(); } catch (...) {}
  try { map_->stop(); } catch (...) {}
}

void Engine::feedSensor(const SensorData& sd) {
  try {
    odom_->feedSensors(sd);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::ODOMETRY)] = true;
    std::cerr << "[engine] odometry 模块异常（已降级）: " << e.what() << std::endl;
  } catch (...) {
    degraded_[int(ModuleKind::ODOMETRY)] = true;
    std::cerr << "[engine] odometry 模块未知异常（已降级）" << std::endl;
  }
}

void Engine::onLmr(const LMR& lmr) {
  pending_.push_back(lmr);
  std::sort(pending_.begin(), pending_.end(),
            [](const LMR& a, const LMR& b) { return a.pose.timestamp < b.pose.timestamp; });
  // 修正（简报缺陷）：原 last_processed_ts_ "≤" 守卫会永久丢弃迟到的早期时间戳
  //（乱序到达 [0.1,3.0,2.0,1.5] 时 3.0 已推进游标，2.0/1.5 被丢弃，仅 2/4 帧入库）。
  // 改为按时间戳集合精确去重：迟到帧仍处理；processed_lmrs_/raw_traj_ 每次重排序，
  // 对外始终按时间戳升序。
  for (const auto& m : pending_) {
    if (!processed_ts_.insert(m.pose.timestamp).second) continue;

    processed_lmrs_.push_back(m);
    raw_traj_.poses.push_back(m.pose);

    if (has_prev_) {
      RelativeConstraint c;
      c.type = ConstraintType::ODOM;
      c.ts_from = prev_pose_.timestamp;
      c.ts_to = m.pose.timestamp;
      c.delta = m.pose.relativeTo(prev_pose_);
      c.info = Eigen::Matrix<double, 6, 6>::Identity();
      try {
        backend_->addConstraint(c);
      } catch (const std::exception& e) {
        degraded_[int(ModuleKind::BACKEND)] = true;
        std::cerr << "[engine] backend 异常: " << e.what() << std::endl;
      }
    }
    prev_pose_ = m.pose;
    has_prev_ = true;

    try {
      reloc_->feedLMR(m);
    } catch (const std::exception& e) {
      degraded_[int(ModuleKind::RELOCALIZATION)] = true;
      std::cerr << "[engine] relocalization 模块异常（已降级，系统按纯里程计运行）: "
                << e.what() << std::endl;
    }
    if (++frames_since_query_ >= query_every_n_) {
      frames_since_query_ = 0;
      try {
        reloc_->query(m);
      } catch (const std::exception& e) {
        degraded_[int(ModuleKind::RELOCALIZATION)] = true;
        std::cerr << "[engine] relocalization 查询异常: " << e.what() << std::endl;
      }
    }
  }
  pending_.clear();
  std::sort(processed_lmrs_.begin(), processed_lmrs_.end(),
            [](const LMR& a, const LMR& b) { return a.pose.timestamp < b.pose.timestamp; });
  std::sort(raw_traj_.poses.begin(), raw_traj_.poses.end(),
            [](const Pose3D& a, const Pose3D& b) { return a.timestamp < b.timestamp; });
}

void Engine::onConstraint(const RelativeConstraint& c) {
  if (c.type == ConstraintType::LOOP) loop_count_++;
  try {
    backend_->addConstraint(c);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::BACKEND)] = true;
    std::cerr << "[engine] backend 添加约束异常: " << e.what() << std::endl;
  }
}

void Engine::onTrajectory(const Trajectory& t) {
  opt_traj_ = t;
  try {
    map_->update(t, processed_lmrs_);
  } catch (const std::exception& e) {
    degraded_[int(ModuleKind::GLOBAL_MAP)] = true;
    std::cerr << "[engine] global_map 模块异常: " << e.what() << std::endl;
  }
  if (result_cb_) result_cb_(t);
}

bool Engine::degraded(int kind) const {
  return kind >= 0 && kind < 4 && degraded_[size_t(kind)];
}

}  // namespace zkyd
