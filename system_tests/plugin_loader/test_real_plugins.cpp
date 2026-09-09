#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>

#include "zkyd_mola/plugin_loader/plugin_metadata.hpp"
#include "zkyd_mola/plugin_loader/typed_plugin_loader.hpp"

using namespace zkyd;
using namespace zkyd::plugin_loader;

namespace {

std::string metadataPath(const std::string& package_name) {
  return std::string{ZKYD_SOURCE_DIR} + "/slam_plugins/" + package_name +
         "/plugin_description.yaml";
}

template <typename Loader>
std::shared_ptr<typename Loader::PluginType> loadRealPlugin(
    Loader& loader, const std::string& class_id) {
  const auto discovered = loader.discover();
  EXPECT_TRUE(discovered.ok()) << discovered.status.message;
  if (!discovered.ok()) {
    return {};
  }
  EXPECT_NE(
      std::find(discovered.value->begin(), discovered.value->end(), class_id),
      discovered.value->end());
  const auto created = loader.create(class_id, "real_plugin");
  EXPECT_TRUE(created.ok()) << created.status.message;
  if (!created.ok()) {
    return {};
  }
  return *created.value;
}

PointCloud asymmetricCloud(std::uint32_t seed) {
  std::mt19937 generator(seed);
  std::uniform_real_distribution<double> x_distribution(-2.5, 2.5);
  std::uniform_real_distribution<double> y_distribution(-1.8, 1.8);
  PointCloud cloud;
  cloud.points.reserve(900);
  for (std::size_t index = 0; index < 900; ++index) {
    const double x = x_distribution(generator);
    const double y = y_distribution(generator);
    const double z =
        0.25 * std::sin(1.7 * x) + 0.18 * std::cos(2.3 * y) + 0.04 * x * y;
    cloud.points.push_back({static_cast<float>(x), static_cast<float>(y),
                            static_cast<float>(z),
                            static_cast<float>(index % 17)});
  }
  return cloud;
}

PointCloud transformed(const PointCloud& cloud,
                       const Eigen::Isometry3d& transform) {
  PointCloud result;
  result.points.reserve(cloud.points.size());
  for (const auto& point : cloud.points) {
    const Eigen::Vector3d output =
        transform * Eigen::Vector3d(point.x, point.y, point.z);
    result.points.push_back({static_cast<float>(output.x()),
                             static_cast<float>(output.y()),
                             static_cast<float>(output.z()), point.intensity});
  }
  return result;
}

}  // namespace

TEST(RealPlugins, MetadataAndPluginlibExposeAllSixAlgorithms) {
  const struct ExpectedPlugin {
    const char* package_name;
    const char* class_id;
    const char* base_class;
  } expected[] = {
      {"backend_gtsam", "zkyd_mola/GtsamBackend", kBackendBaseClass},
      {"detector_scancontext", "zkyd_mola/ScanContextDetector",
       kLoopDetectorBaseClass},
      {"registration_open3d", "zkyd_mola/Open3dGicpRegistration",
       kRegistrationBaseClass},
      {"map_voxel", "zkyd_mola/VoxelGlobalMap", kGlobalMapBaseClass},
      {"projection_occupancy", "zkyd_mola/HeightFilteredProjection",
       kMapProjectionBaseClass},
  };
  for (const auto& plugin : expected) {
    const auto metadata = parsePluginMetadata(metadataPath(plugin.package_name),
                                              plugin.base_class);
    ASSERT_TRUE(metadata.ok()) << metadata.status.message;
    EXPECT_EQ(metadata.value->classId(), plugin.class_id);
  }

  const std::string source_metadata =
      std::string{ZKYD_SOURCE_DIR} +
      "/slam_ros/fastlio2_adapter/plugin_description.yaml";
  const auto parsed_source =
      parsePluginMetadata(source_metadata, kLmrSourceBaseClass);
  ASSERT_TRUE(parsed_source.ok()) << parsed_source.status.message;
  EXPECT_EQ(parsed_source.value->classId(), "zkyd_mola/FastLio2Adapter");

  SourcePluginLoader source_loader;
  BackendPluginLoader backend_loader;
  LoopDetectorPluginLoader detector_loader;
  RegistrationPluginLoader registration_loader;
  GlobalMapPluginLoader map_loader;
  MapProjectionPluginLoader projection_loader;
  EXPECT_TRUE(loadRealPlugin(source_loader, "zkyd_mola/FastLio2Adapter"));
  EXPECT_TRUE(loadRealPlugin(backend_loader, expected[0].class_id));
  EXPECT_TRUE(loadRealPlugin(detector_loader, expected[1].class_id));
  EXPECT_TRUE(loadRealPlugin(registration_loader, expected[2].class_id));
  EXPECT_TRUE(loadRealPlugin(map_loader, expected[3].class_id));
  EXPECT_TRUE(loadRealPlugin(projection_loader, expected[4].class_id));
}

TEST(Open3dGicpRegistration, RecoversKnownRigidTransform) {
  RegistrationPluginLoader loader;
  auto registration =
      loadRealPlugin(loader, "zkyd_mola/Open3dGicpRegistration");
  ASSERT_TRUE(registration);

  ParameterMap parameters;
  parameters["max_correspondence_distance_m"] = 1.0;
  parameters["min_overlap"] = 0.7;
  parameters["max_fitness"] = 0.08;
  parameters["max_iterations"] = std::int64_t{100};
  ASSERT_TRUE(registration->configure(parameters).isOk());
  ASSERT_TRUE(registration->resetSession().isOk());
  ASSERT_TRUE(registration->start().isOk());

  LocalSubmap candidate;
  candidate.anchor_keyframe_id = 7;
  candidate.points_in_anchor_frame = asymmetricCloud(42);
  Eigen::Isometry3d expected = Eigen::Isometry3d::Identity();
  expected.linear() =
      Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  expected.translation() = Eigen::Vector3d(0.4, -0.15, 0.05);
  LocalMapFrame current;
  current.keyframe_id = 19;
  current.local_cloud =
      transformed(candidate.points_in_anchor_frame, expected.inverse());

  const auto aligned = registration->align(current, candidate, Pose3D{});

  ASSERT_TRUE(aligned.ok()) << aligned.status.message;
  ASSERT_TRUE(aligned.value->converged);
  EXPECT_GT(aligned.value->overlap, 0.9);
  EXPECT_LT(aligned.value->fitness, 0.03);
  EXPECT_LT(
      (aligned.value->T_candidate_current.t - expected.translation()).norm(),
      0.03);
  EXPECT_LT(aligned.value->T_candidate_current.q.angularDistance(
                Eigen::Quaterniond(expected.linear())),
            0.02);
  EXPECT_TRUE(validateInformation(aligned.value->information).isOk());
  EXPECT_TRUE(registration->stop().isOk());
}

TEST(Open3dGicpRegistration, LowOverlapReturnsAnUnconvergedResult) {
  RegistrationPluginLoader loader;
  auto registration =
      loadRealPlugin(loader, "zkyd_mola/Open3dGicpRegistration");
  ASSERT_TRUE(registration);
  ParameterMap parameters;
  parameters["max_correspondence_distance_m"] = 0.5;
  parameters["min_overlap"] = 0.5;
  parameters["max_fitness"] = 0.1;
  ASSERT_TRUE(registration->configure(parameters).isOk());
  ASSERT_TRUE(registration->resetSession().isOk());
  ASSERT_TRUE(registration->start().isOk());

  LocalSubmap candidate;
  candidate.points_in_anchor_frame = asymmetricCloud(9);
  LocalMapFrame current;
  current.local_cloud = transformed(
      candidate.points_in_anchor_frame,
      Eigen::Translation3d(50.0, 0.0, 0.0) * Eigen::Isometry3d::Identity());

  const auto aligned = registration->align(current, candidate, Pose3D{});

  ASSERT_TRUE(aligned.ok()) << aligned.status.message;
  EXPECT_FALSE(aligned.value->converged);
  EXPECT_LT(aligned.value->overlap, 0.5);
  EXPECT_TRUE(registration->stop().isOk());
}

TEST(Open3dGicpRegistration, ClampsHessianInformationToStableSpdBounds) {
  RegistrationPluginLoader loader;
  auto registration =
      loadRealPlugin(loader, "zkyd_mola/Open3dGicpRegistration");
  ASSERT_TRUE(registration);
  ParameterMap parameters;
  parameters["max_correspondence_distance_m"] = 0.5;
  parameters["min_overlap"] = 0.9;
  parameters["max_fitness"] = 0.01;
  ASSERT_TRUE(registration->configure(parameters).isOk());
  ASSERT_TRUE(registration->resetSession().isOk());
  ASSERT_TRUE(registration->start().isOk());

  LocalSubmap candidate;
  candidate.points_in_anchor_frame = asymmetricCloud(31);
  for (PointXYZI& point : candidate.points_in_anchor_frame.points) {
    point.x *= 1000.0F;
    point.y *= 1000.0F;
    point.z *= 1000.0F;
  }
  LocalMapFrame current;
  current.local_cloud = candidate.points_in_anchor_frame;

  const auto aligned = registration->align(current, candidate, Pose3D{});

  ASSERT_TRUE(aligned.ok()) << aligned.status.message;
  ASSERT_TRUE(aligned.value->converged);
  Eigen::SelfAdjointEigenSolver<Matrix6d> eigen_solver(
      aligned.value->information);
  ASSERT_EQ(eigen_solver.info(), Eigen::Success);
  EXPECT_GE(eigen_solver.eigenvalues().minCoeff(), 1e-3 - 1e-9);
  EXPECT_LE(eigen_solver.eigenvalues().maxCoeff(), 1e6 + 1e-6);
  EXPECT_TRUE(validateInformation(aligned.value->information).isOk());
  EXPECT_TRUE(registration->stop().isOk());
}

TEST(Open3dGicpRegistration, ClampsRightTangentInformationAfterNonzeroTranslation) {
  RegistrationPluginLoader loader;
  auto registration =
      loadRealPlugin(loader, "zkyd_mola/Open3dGicpRegistration");
  ASSERT_TRUE(registration);
  ParameterMap parameters;
  parameters["max_correspondence_distance_m"] = 0.5;
  parameters["min_overlap"] = 0.9;
  parameters["max_fitness"] = 0.01;
  ASSERT_TRUE(registration->configure(parameters).isOk());
  ASSERT_TRUE(registration->resetSession().isOk());
  ASSERT_TRUE(registration->start().isOk());

  LocalSubmap candidate;
  candidate.points_in_anchor_frame = asymmetricCloud(31);
  for (PointXYZI& point : candidate.points_in_anchor_frame.points) {
    point.x *= 1000.0F;
    point.y *= 1000.0F;
    point.z *= 1000.0F;
  }
  LocalMapFrame current;
  Pose3D guess;
  guess.t = Eigen::Vector3d(3000., -2000., 1000.);
  current.local_cloud = transformed(candidate.points_in_anchor_frame,
                                    guess.toIsometry().inverse());

  const auto aligned = registration->align(current, candidate, guess);

  ASSERT_TRUE(aligned.ok()) << aligned.status.message;
  ASSERT_TRUE(aligned.value->converged);
  Eigen::SelfAdjointEigenSolver<Matrix6d> eigen_solver(
      aligned.value->information);
  ASSERT_EQ(eigen_solver.info(), Eigen::Success);
  EXPECT_GE(eigen_solver.eigenvalues().minCoeff(), 1e-3 - 1e-9);
  EXPECT_LE(eigen_solver.eigenvalues().maxCoeff(), 1e6 + 1e-6);
  EXPECT_TRUE(validateInformation(aligned.value->information).isOk());
  EXPECT_TRUE(registration->stop().isOk());
}

TEST(HeightFilteredProjection, PreservesRevisionFrameAndGridGeometry) {
  MapProjectionPluginLoader loader;
  auto projection =
      loadRealPlugin(loader, "zkyd_mola/HeightFilteredProjection");
  ASSERT_TRUE(projection);
  ParameterMap parameters;
  parameters["resolution_m"] = 0.2;
  parameters["min_height_m"] = -0.2;
  parameters["max_height_m"] = 1.0;
  parameters["occupied_value"] = std::int64_t{100};
  ASSERT_TRUE(projection->configure(parameters).isOk());
  ASSERT_TRUE(projection->resetSession().isOk());
  ASSERT_TRUE(projection->start().isOk());

  MapRevision map;
  map.revision_id = 23;
  map.frame_id = "map";
  map.points.points = {
      {-0.1F, -0.1F, 0.0F, 0.0F},
      {0.1F, 0.1F, 0.5F, 0.0F},
      {20.0F, 20.0F, 2.0F, 0.0F},
  };
  const auto grid = projection->project(map);

  ASSERT_TRUE(grid.ok()) << grid.status.message;
  EXPECT_EQ(grid.value->revision_id, map.revision_id);
  EXPECT_EQ(grid.value->frame_id, map.frame_id);
  EXPECT_DOUBLE_EQ(grid.value->resolution_m, 0.2);
  EXPECT_EQ(grid.value->cells.size(),
            static_cast<std::size_t>(grid.value->width) * grid.value->height);
  EXPECT_EQ(std::count(grid.value->cells.begin(), grid.value->cells.end(),
                       std::int8_t{100}),
            2);
  EXPECT_LE(grid.value->origin.t.x(), -0.1);
  EXPECT_LE(grid.value->origin.t.y(), -0.1);
  EXPECT_TRUE(projection->stop().isOk());
}
