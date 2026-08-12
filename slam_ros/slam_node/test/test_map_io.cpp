#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <system_error>

#include "zkyd_mola/slam_node/map_io.hpp"

namespace {

using namespace zkyd;
using namespace zkyd::slam_node;

class TempDirectory {
 public:
  TempDirectory() {
    path_ = std::filesystem::temp_directory_path() /
            ("zkyd-mola-map-io-" + std::to_string(::getpid()) + "-" +
             std::to_string(sequence_++));
    std::filesystem::create_directories(path_);
  }

  ~TempDirectory() {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }

  const std::filesystem::path& path() const { return path_; }

 private:
  static inline std::size_t sequence_ = 0;
  std::filesystem::path path_;
};

std::string readFile(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(input),
          std::istreambuf_iterator<char>()};
}

void writeFile(const std::filesystem::path& path, const std::string& data) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  output << data;
}

MapArchive archive() {
  MapArchive result;
  result.provenance.frames = FrameNames{};
  result.provenance.plugins = {
      "test/Source",  "test/Detector", "test/Registration",
      "test/Backend", "test/Map",      "test/Projection",
  };
  result.provenance.parameter_summary = {{"mode", "mapping"},
                                         {"max_lateness_ms", "100"}};

  for (KeyframeId id = 1; id <= 2; ++id) {
    LocalMapFrame frame;
    frame.keyframe_id = id;
    frame.timestamp_ns = static_cast<TimestampNs>(id) * 1'000'000'000LL;
    frame.odom_frame = "odom";
    frame.base_frame = "base_link";
    frame.cloud_frame = "lidar_link";
    frame.T_odom_base.t.x() = static_cast<double>(id);
    result.snapshot.committed_frames.push_back(frame);
  }

  TrajectoryRevision trajectory;
  trajectory.revision_id = 7;
  trajectory.T_map_base_by_keyframe[1].t.x() = 10.0;
  trajectory.T_map_base_by_keyframe[2].t.x() = 20.0;
  result.snapshot.trajectory = trajectory;

  MapRevision map;
  map.revision_id = 7;
  map.frame_id = "map";
  map.points.points = {{1.0F, 2.0F, 3.0F, 4.0F}, {5.0F, 6.0F, 7.0F, 8.0F}};
  result.snapshot.map = map;

  OccupancyGrid2D occupancy;
  occupancy.revision_id = 7;
  occupancy.frame_id = "map";
  occupancy.resolution_m = 0.25;
  occupancy.width = 2;
  occupancy.height = 2;
  occupancy.origin.t.x() = -1.0;
  occupancy.origin.t.y() = -2.0;
  occupancy.cells = {0, 100, -1, 50};
  result.snapshot.occupancy = occupancy;
  result.snapshot.session_state.accepted_frames = 2;
  result.snapshot.session_state.trajectory_revision = 7;
  result.snapshot.session_state.map_revision = 7;
  return result;
}

TEST(MapIo, SavesFiveNonEmptyFilesAndLoadsValidatedRoundTrip) {
  TempDirectory temporary;
  const auto destination = temporary.path() / "archive";

  ASSERT_TRUE(saveMapArchive(destination, archive()).isOk());
  for (const char* filename :
       {"map.pcd", "map.pgm", "map.yaml", "trajectory.csv", "session.json"}) {
    const auto path = destination / filename;
    EXPECT_TRUE(std::filesystem::is_regular_file(path)) << path;
    EXPECT_GT(std::filesystem::file_size(path), 0U) << path;
  }
  const std::string pgm = readFile(destination / "map.pgm");
  std::size_t payload = 0;
  for (int newline = 0; newline < 3; ++newline) {
    payload = pgm.find('\n', payload) + 1;
    ASSERT_NE(payload, 0U);
  }
  ASSERT_LT(payload, pgm.size());
  EXPECT_EQ(static_cast<std::uint8_t>(pgm[payload]), 205U);

  const auto loaded = loadMapArchive(destination);
  ASSERT_TRUE(loaded.ok()) << loaded.status.message;
  ASSERT_TRUE(loaded.value->snapshot.trajectory.has_value());
  ASSERT_TRUE(loaded.value->snapshot.map.has_value());
  ASSERT_TRUE(loaded.value->snapshot.occupancy.has_value());
  EXPECT_EQ(loaded.value->snapshot.trajectory->revision_id, 7U);
  EXPECT_EQ(loaded.value->snapshot.map->points.points.size(), 2U);
  EXPECT_EQ(loaded.value->snapshot.occupancy->cells.size(), 4U);
  EXPECT_EQ(loaded.value->snapshot.occupancy->cells,
            archive().snapshot.occupancy->cells);
  EXPECT_EQ(loaded.value->snapshot.committed_frames.size(), 2U);
  EXPECT_EQ(loaded.value->provenance.plugins.backend, "test/Backend");
}

TEST(MapIo, RejectsCorruptHashAndUnsupportedFormatVersion) {
  TempDirectory temporary;
  const auto destination = temporary.path() / "archive";
  ASSERT_TRUE(saveMapArchive(destination, archive()).isOk());

  writeFile(destination / "map.pcd",
            readFile(destination / "map.pcd") + "corruption\n");
  auto loaded = loadMapArchive(destination);
  EXPECT_FALSE(loaded.ok());
  EXPECT_EQ(loaded.status.code, ErrorCode::InvalidData);
  EXPECT_NE(loaded.status.message.find("sha256"), std::string::npos);

  ASSERT_TRUE(saveMapArchive(destination, archive()).isOk());
  std::string session = readFile(destination / "session.json");
  const std::string supported = "\"format_version\": 1";
  const auto version = session.find(supported);
  ASSERT_NE(version, std::string::npos);
  session.replace(version, supported.size(), "\"format_version\": 99");
  writeFile(destination / "session.json", session);
  loaded = loadMapArchive(destination);
  EXPECT_FALSE(loaded.ok());
  EXPECT_EQ(loaded.status.code, ErrorCode::InvalidData);
  EXPECT_NE(loaded.status.message.find("format_version"), std::string::npos);

  ASSERT_TRUE(saveMapArchive(destination, archive()).isOk());
  session = readFile(destination / "session.json");
  const std::string original_parameter = "\"mapping\"";
  const auto parameter = session.find(original_parameter);
  ASSERT_NE(parameter, std::string::npos);
  session.replace(parameter, original_parameter.size(), "\"localization\"");
  writeFile(destination / "session.json", session);
  loaded = loadMapArchive(destination);
  EXPECT_FALSE(loaded.ok());
  EXPECT_EQ(loaded.status.code, ErrorCode::InvalidData);
  EXPECT_NE(loaded.status.message.find("parameter sha256"), std::string::npos);
}

TEST(MapIo, FailedReplacementPreservesPreviousArchive) {
  TempDirectory temporary;
  const auto destination = temporary.path() / "archive";
  ASSERT_TRUE(saveMapArchive(destination, archive()).isOk());
  const std::string original_session = readFile(destination / "session.json");
  const std::string original_map = readFile(destination / "map.pcd");

  MapArchive invalid = archive();
  invalid.snapshot.map->points.points.clear();
  EXPECT_FALSE(saveMapArchive(destination, invalid).isOk());
  EXPECT_EQ(readFile(destination / "session.json"), original_session);
  EXPECT_EQ(readFile(destination / "map.pcd"), original_map);
  EXPECT_TRUE(loadMapArchive(destination).ok());

  const Status unwritable =
      saveMapArchive("/proc/zkyd-mola-map-test/archive", archive());
  EXPECT_FALSE(unwritable.isOk());
}

}  // namespace
