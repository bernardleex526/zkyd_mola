#include <gtest/gtest.h>
#include "slam_core/datatypes.hpp"

using namespace zkyd;

TEST(Pose3D, DefaultIsIdentity) {
  Pose3D p;
  EXPECT_TRUE(p.toIsometry().isApprox(Eigen::Isometry3d::Identity()));
}

TEST(Pose3D, ComposeAndRelativeRoundtrip) {
  Pose3D a;
  a.t = Eigen::Vector3d(1, 2, 3);
  Pose3D b;
  b.t = Eigen::Vector3d(4, 5, 6);
  b.q = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()));
  Pose3D rel = b.relativeTo(a);          // a ⊕ rel == b
  Pose3D check = a.composedWith(rel);
  EXPECT_TRUE(check.toIsometry().isApprox(b.toIsometry(), 1e-9));
}

TEST(PointCloud, VoxelDownsampleReduces) {
  PointCloud c;
  for (int i = 0; i < 1000; ++i) {
    c.points.push_back({float(i % 10), float((i / 10) % 10), 0.f, 0.f});
  }
  auto d = c.downsampleVoxel(1.0f);
  EXPECT_GE(d.points.size(), 1u);
  EXPECT_LE(d.points.size(), 100u);      // 10x10 网格 → 最多 100 个体素
}

TEST(Trajectory, InterpolatesByTimestamp) {
  Trajectory t;
  Pose3D p0;
  p0.timestamp = 0.0;
  t.poses.push_back(p0);
  Pose3D p1;
  p1.timestamp = 10.0;
  p1.t = Eigen::Vector3d(10, 0, 0);
  t.poses.push_back(p1);
  Pose3D m = t.interpolate(5.0);
  EXPECT_NEAR(m.t.x(), 5.0, 1e-9);
  EXPECT_DOUBLE_EQ(m.timestamp, 5.0);
}
