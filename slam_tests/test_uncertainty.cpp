#include <gtest/gtest.h>
#include "zkyd_mola/core/uncertainty.hpp"

using namespace zkyd;
namespace {
Pose3D perturb(Pose3D pose, int column, double amount) {
  if (column < 3) {
    pose.q = Eigen::Quaterniond(Eigen::AngleAxisd(amount, Eigen::Vector3d::Unit(column))) * pose.q;
  } else pose.t[column - 3] += amount;
  return pose;
}
Eigen::Matrix<double,6,1> residual(const Pose3D& nominal, const Pose3D& first, const Pose3D& second) {
  const auto relative = first.toIsometry().inverse() * second.toIsometry();
  const Eigen::Isometry3d error = nominal.toIsometry().inverse() * relative;
  const Eigen::AngleAxisd rotation(error.rotation());
  Eigen::Matrix<double,6,1> value;
  value.head<3>() = rotation.axis() * rotation.angle();
  value.tail<3>() = error.translation();
  return value;
}
}

TEST(OdometryUncertainty, MatchesIndependentNumericalRelativePoseJacobians) {
  LocalMapFrame first, second;
  first.T_odom_base.t = Eigen::Vector3d(3., -1., 2.);
  second.T_odom_base.t = Eigen::Vector3d(4., 2., -1.);
  first.T_odom_base.q = Eigen::Quaterniond(Eigen::AngleAxisd(.7, Eigen::Vector3d(1.,2.,3.).normalized()));
  second.T_odom_base.q = Eigen::Quaterniond(Eigen::AngleAxisd(-.4, Eigen::Vector3d(2.,-1.,1.).normalized()));
  Matrix6d lower = Matrix6d::Identity();
  lower(4,0)=.2; lower(5,2)=-.3;
  first.odom_covariance = .03 * lower * lower.transpose();
  second.odom_covariance = .02 * Matrix6d::Identity();
  const auto nominal = second.T_odom_base.relativeTo(first.T_odom_base);
  Matrix6d a, b;
  constexpr double eps = 1e-6;
  for (int i=0; i<6; ++i) {
    a.col(i) = (residual(nominal,perturb(first.T_odom_base,i,eps),second.T_odom_base) -
                residual(nominal,perturb(first.T_odom_base,i,-eps),second.T_odom_base))/(2*eps);
    b.col(i) = (residual(nominal,first.T_odom_base,perturb(second.T_odom_base,i,eps)) -
                residual(nominal,first.T_odom_base,perturb(second.T_odom_base,i,-eps)))/(2*eps);
  }
  const Matrix6d expected = a*first.odom_covariance*a.transpose()+b*second.odom_covariance*b.transpose();
  const auto result = relativeOdometryInformation(first,second);
  ASSERT_TRUE(result.ok()) << result.status.message;
  EXPECT_TRUE(result.value->inverse().isApprox(expected,1e-7));
}

TEST(OdometryUncertainty, RespectsReportedNoiseAndDoesNotTrustMissingCovariance) {
  LocalMapFrame first, second;
  first.odom_covariance = second.odom_covariance = .01 * Matrix6d::Identity();
  auto result = relativeOdometryInformation(first,second);
  ASSERT_TRUE(result.ok());
  EXPECT_NEAR((*result.value)(3,3),50.,1e-9);
  first.odom_covariance.setZero(); second.odom_covariance.setZero();
  result = relativeOdometryInformation(first,second);
  ASSERT_TRUE(result.ok());
  EXPECT_NEAR((*result.value)(3,3),.5,1e-9);
}


TEST(RegistrationUncertainty, RightInformationMatchesPointResidualDerivatives) {
  Pose3D transform;
  transform.t = Eigen::Vector3d(4., -2., 1.);
  transform.q = Eigen::Quaterniond(Eigen::AngleAxisd(.8, Eigen::Vector3d(1.,2.,-1.).normalized()));
  Matrix6d left = Matrix6d::Zero(), expected = Matrix6d::Zero();
  for (const Eigen::Vector3d source : {Eigen::Vector3d(1.,0.,0.), Eigen::Vector3d(0.,2.,0.),
                                      Eigen::Vector3d(0.,0.,3.), Eigen::Vector3d(-1.,-2.,1.)}) {
    const Eigen::Vector3d target = transform.toIsometry()*source;
    Eigen::Matrix3d skew;
    skew << 0.,-target.z(),target.y(),target.z(),0.,-target.x(),-target.y(),target.x(),0.;
    Eigen::Matrix<double,3,6> jl, jr;
    jl.leftCols<3>()=-skew; jl.rightCols<3>().setIdentity();
    left += jl.transpose()*jl;
    constexpr double eps=1e-6;
    for (int i=0;i<6;++i) {
      const Eigen::Vector3d positive=transform.toIsometry()*perturb(Pose3D{},i,eps).toIsometry()*source;
      const Eigen::Vector3d negative=transform.toIsometry()*perturb(Pose3D{},i,-eps).toIsometry()*source;
      jr.col(i)=(positive-negative)/(2*eps);
    }
    expected += jr.transpose()*jr;
  }
  const auto result=rightTangentInformation(transform,left);
  ASSERT_TRUE(result.ok()) << result.status.message;
  EXPECT_TRUE(result.value->isApprox(expected,1e-7));
}

TEST(OdometryUncertainty, RejectsDifferentCoordinateFrames) {
  LocalMapFrame previous, current;
  previous.odom_frame = "odom_a";
  current.odom_frame = "odom_b";
  EXPECT_FALSE(relativeOdometryInformation(previous, current).ok());
  current.odom_frame = previous.odom_frame;
  previous.base_frame = "base_a";
  current.base_frame = "base_b";
  EXPECT_FALSE(relativeOdometryInformation(previous, current).ok());
}
