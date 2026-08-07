#include <gtest/gtest.h>
#include "slam_core/scan_context.hpp"
#include <cmath>

using namespace zkyd;

namespace {
// 合成"场景"点云：5 环 × 16 方位角的星形；cell_id 决定每环删除哪些方位角
// （(k+cell_id)%3==0 的删除）→ 不同 cell_id 支撑集不同 → 相似度实测 ≈0.858，
// 同 cell_id → 1.0（测试阈值取 0.7；不同 cell 的 0.858 > 0.7 不做匹配判据，
// 场景分离依赖 min_ts_gap，见 test_reloc_scancontext）
PointCloud makeSceneCloud(double ts, int cell_id) {
  PointCloud c;
  c.timestamp = ts;
  for (int ring = 0; ring < 5; ++ring) {
    const double r = 2.0 + ring * 4.0;
    const double z = 0.5 + ring * 0.4;
    for (int k = 0; k < 16; ++k) {
      if ((k + cell_id) % 3 == 0) continue;
      const double az = 2.0 * M_PI * k / 16.0;
      c.points.push_back({float(r * std::cos(az)), float(r * std::sin(az)), float(z), 0.f});
    }
  }
  return c;
}

// 单面墙合成点云：x ∈ [0.5, 5]，y=0
PointCloud makeWallCloud(double ts) {
  PointCloud c;
  c.timestamp = ts;
  for (int i = 0; i < 30; ++i)
    for (int j = 0; j < 5; ++j)
      c.points.push_back({0.5f + 0.15f * i, 0.f, 0.1f * j, 0.f});
  return c;
}
}  // namespace

TEST(ScanContext, SamePlaceHighScore) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  auto cand = index.query(100.0, makeSceneCloud(100.0, 0));
  ASSERT_TRUE(cand.has_value());
  EXPECT_DOUBLE_EQ(cand->ts, 0.0);
  EXPECT_GT(cand->score, 0.9);
}

TEST(ScanContext, DifferentPlaceLowScore) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  auto cand = index.query(100.0, makeWallCloud(100.0));
  EXPECT_FALSE(cand.has_value());  // 分数低于阈值 → 无候选
}

TEST(ScanContext, RejectsTemporallyRecent) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  index.add(1.0, makeSceneCloud(1.0, 0));
  EXPECT_FALSE(index.query(2.0, makeSceneCloud(2.0, 0)).has_value());
  EXPECT_TRUE(index.query(10.0, makeSceneCloud(10.0, 0)).has_value());
}

TEST(ScanContext, RotationInvariant) {
  ScanContextIndex index;
  ScanContextParams p;
  p.score_threshold = 0.7;
  p.min_ts_gap = 5.0;
  index.configure(p);
  index.add(0.0, makeSceneCloud(0.0, 0));
  // 旋转 30° 后同样场景 → 列移位对齐，相似度仍高
  PointCloud rotated = makeSceneCloud(100.0, 0);
  const double rot = M_PI / 6.0;
  for (auto& pt : rotated.points) {
    const float x = pt.x, y = pt.y;
    pt.x = float(x * std::cos(rot) - y * std::sin(rot));
    pt.y = float(x * std::sin(rot) + y * std::cos(rot));
  }
  auto cand = index.query(100.0, rotated);
  ASSERT_TRUE(cand.has_value());
  EXPECT_GT(cand->score, 0.9);
}
