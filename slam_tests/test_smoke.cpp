#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "slam_core/version.hpp"

TEST(Smoke, EigenAvailable) {
  Eigen::Matrix3d m = Eigen::Matrix3d::Identity();
  EXPECT_TRUE(m.isIdentity());
}

TEST(Smoke, VersionString) {
  EXPECT_EQ(zkyd::version(), "0.1.0");
}
