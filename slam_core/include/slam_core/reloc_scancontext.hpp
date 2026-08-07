#pragma once
#include "slam_core/module.hpp"
#include "slam_core/scan_context.hpp"
#include <map>

namespace zkyd {

class ScanContextReloc : public RelocalizationModule {
 public:
  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "scancontext_reloc"; }
  void feedLMR(const LMR& lmr) override;
  void query(const LMR& lmr) override;
  size_t dbSize() const { return index_.size(); }

 private:
  ScanContextIndex index_;
  ScanContextParams params_;
  double last_query_ts_ = -1.0;
  double min_query_interval_ = 0.5;  // 与 demo 配置一致（查询每 5 帧×0.1s=0.5s 一次，须 ≤ 此值才不被抑制）
  std::map<double, Pose3D> pose_by_ts_;
};

}  // namespace zkyd
