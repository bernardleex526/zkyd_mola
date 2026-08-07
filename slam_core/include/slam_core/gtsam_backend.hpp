#pragma once
#include "slam_core/module.hpp"
#include <memory>

namespace zkyd {

struct GtsamBackendImpl;

class GtsamBackend : public BackendModule {
 public:
  GtsamBackend();
  ~GtsamBackend() override;

  void configure(const YAML::Node& cfg) override;
  void start() override;
  void stop() override;
  std::string name() const override { return "gtsam_backend"; }

  void addConstraint(const RelativeConstraint& c) override;
  void optimize() override;

  size_t graphSize() const;
  size_t keyCount() const;

 private:
  int keyOf(double ts);
  std::unique_ptr<GtsamBackendImpl> impl_;
};

}  // namespace zkyd
