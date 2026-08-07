#include <gtest/gtest.h>
#include "slam_core/reloc_scancontext.hpp"
#include <cmath>

using namespace zkyd;

namespace {
PointCloud makeSceneCloud(double ts, int cell_id) {
  PointCloud c;
  c.timestamp = ts;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + cell_id) % 3 == 0) continue;  // cell 不同 → 支撑集不同 → 相似度显著低于同 cell（1.0）；实测相邻 cell ≈0.858
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

LMR makeLMR(double ts, const PointCloud& cloud, const Eigen::Vector3d& t) {
  LMR lmr;
  lmr.pose.timestamp = ts;
  lmr.pose.t = t;
  lmr.cloud = cloud;
  return lmr;
}
}  // namespace

TEST(ScanContextReloc, EmitsLoopConstraintOnRevisit) {
  ScanContextReloc reloc;
  YAML::Node cfg;
  cfg["score_threshold"] = 0.7;
  cfg["min_ts_gap"] = 5.0;
  cfg["min_query_interval"] = 0.0;  // 每次 query 都执行
  reloc.configure(cfg);
  reloc.start();

  std::vector<RelativeConstraint> got;
  reloc.setConstraintCallback([&](const RelativeConstraint& c) { got.push_back(c); });

  reloc.feedLMR(makeLMR(0.0, makeSceneCloud(0.0, 0), Eigen::Vector3d::Zero()));
  // 不同场景帧：cell_id 1 vs 0 相似度实测 ≈0.858 > 阈值 0.7——本测试不靠相似度分离，
  // 靠 min_ts_gap=5 拒绝（帧 0 与帧 1 时间差 1s < 5s，无候选）
  reloc.feedLMR(makeLMR(1.0, makeSceneCloud(1.0, 1), Eigen::Vector3d(1, 0, 0)));
  reloc.query(makeLMR(1.0, makeSceneCloud(1.0, 1), Eigen::Vector3d(1, 0, 0)));
  EXPECT_TRUE(got.empty());

  // 重访帧 0（同 cell_id、时间间隔 ≥ min_ts_gap）
  reloc.feedLMR(makeLMR(10.0, makeSceneCloud(10.0, 0), Eigen::Vector3d(2, 0, 0)));
  reloc.query(makeLMR(10.0, makeSceneCloud(10.0, 0), Eigen::Vector3d(2, 0, 0)));

  ASSERT_EQ(got.size(), 1u);
  EXPECT_EQ(got[0].type, ConstraintType::LOOP);
  EXPECT_DOUBLE_EQ(got[0].ts_from, 0.0);
  EXPECT_DOUBLE_EQ(got[0].ts_to, 10.0);
  EXPECT_TRUE(got[0].delta.toIsometry().isApprox(Eigen::Isometry3d::Identity(), 1e-12));
  EXPECT_GT(got[0].info(0, 0), 0.0);  // 分数加权的正信息
}

TEST(ScanContextReloc, RespectsQueryInterval) {
  ScanContextReloc reloc;
  YAML::Node cfg;
  cfg["score_threshold"] = 0.7;
  cfg["min_ts_gap"] = 5.0;
  cfg["min_query_interval"] = 10.0;  // 间隔不足 → 不查询
  reloc.configure(cfg);
  reloc.start();

  int n = 0;
  reloc.setConstraintCallback([&](const RelativeConstraint&) { n++; });
  reloc.feedLMR(makeLMR(0.0, makeSceneCloud(0.0, 0), Eigen::Vector3d::Zero()));
  reloc.query(makeLMR(2.0, makeSceneCloud(2.0, 0), Eigen::Vector3d(1, 0, 0)));
  reloc.query(makeLMR(4.0, makeSceneCloud(4.0, 0), Eigen::Vector3d(1, 0, 0)));
  EXPECT_EQ(n, 0);  // 2.0-0.0=2 < 10，4.0-2.0=2 < 10 → 均被抑制
}
