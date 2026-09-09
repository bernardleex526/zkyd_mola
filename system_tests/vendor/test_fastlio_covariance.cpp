#include "ros_covariance.hpp"
#include <Eigen/Geometry>
#include <cassert>

int main() {
  Eigen::Matrix<double,6,6> covariance = Eigen::Matrix<double,6,6>::Zero();
  covariance.diagonal() << 1., 2., 3., 4., 5., 6.;
  covariance(0,3) = covariance(3,0) = .2;
  const Eigen::Matrix3d rotation = Eigen::AngleAxisd(1.5707963267948966, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const auto actual = fastlioRosPoseCovariance(covariance, rotation);
  assert(std::abs(actual(0,0)-1.)<1e-9);
  assert(std::abs(actual(3,3)-5.)<1e-9);
  assert(std::abs(actual(4,4)-4.)<1e-9);
  assert(std::abs(actual(0,4)-.2)<1e-9);
  assert(std::abs(actual(4,0)-.2)<1e-9);
  assert(actual.isApprox(actual.transpose(),1e-12));
}
