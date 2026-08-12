#include "zkyd_mola/slam_node/map_io.hpp"

#include <fcntl.h>
#include <linux/fs.h>
#include <openssl/evp.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "zkyd_mola/core/types.hpp"

namespace zkyd::slam_node {
namespace {

using Json = nlohmann::json;

constexpr int kFormatVersion = 1;
constexpr const char* kPcdFile = "map.pcd";
constexpr const char* kPgmFile = "map.pgm";
constexpr const char* kYamlFile = "map.yaml";
constexpr const char* kTrajectoryFile = "trajectory.csv";
constexpr const char* kSessionFile = "session.json";
constexpr std::array<const char*, 4> kHashedPayloads{
    kPcdFile, kPgmFile, kYamlFile, kTrajectoryFile};

Status mapIoError(ErrorCode code, std::string operation, std::string message) {
  return Status::error(code, "map_io", std::move(operation),
                       std::move(message));
}

std::string systemMessage(const std::string& prefix) {
  return prefix + ": " + std::strerror(errno);
}

Status validateFrames(const FrameNames& frames) {
  if (frames.map.empty() || frames.odom.empty() || frames.base.empty() ||
      frames.lidar.empty() || frames.imu.empty() || frames.map == frames.odom ||
      frames.map == frames.base || frames.odom == frames.base) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "archive frame names are invalid");
  }
  return Status::okStatus();
}

Status validatePlugins(const PluginClassIds& plugins) {
  if (plugins.source.empty() || plugins.detector.empty() ||
      plugins.registration.empty() || plugins.backend.empty() ||
      plugins.global_map.empty() || plugins.projection.empty()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "archive plugin class ids must be non-empty");
  }
  return Status::okStatus();
}

Status validateArchive(const MapArchive& archive) {
  if (const Status status = validateFrames(archive.provenance.frames);
      !status.isOk()) {
    return status;
  }
  if (const Status status = validatePlugins(archive.provenance.plugins);
      !status.isOk()) {
    return status;
  }
  for (const auto& [name, value] : archive.provenance.parameter_summary) {
    static_cast<void>(value);
    if (name.empty()) {
      return mapIoError(ErrorCode::InvalidData, "validate",
                        "parameter summary contains an empty name");
    }
  }

  const EngineOutputSnapshot& snapshot = archive.snapshot;
  if (!snapshot.trajectory.has_value() || !snapshot.map.has_value() ||
      !snapshot.occupancy.has_value()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "trajectory, 3D map, and occupancy map are required");
  }
  const RevisionId revision = snapshot.trajectory->revision_id;
  if (revision == 0U || snapshot.map->revision_id != revision ||
      snapshot.occupancy->revision_id != revision ||
      snapshot.session_state.trajectory_revision != revision ||
      snapshot.session_state.map_revision != revision) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "archive revisions are missing or inconsistent");
  }
  if (snapshot.map->frame_id != archive.provenance.frames.map ||
      snapshot.occupancy->frame_id != archive.provenance.frames.map) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "map frames do not match archive provenance");
  }
  if (snapshot.committed_frames.empty() ||
      snapshot.trajectory->T_map_base_by_keyframe.size() !=
          snapshot.committed_frames.size()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "trajectory and committed keyframe counts differ");
  }
  std::map<KeyframeId, TimestampNs> unique_frames;
  for (const LocalMapFrame& frame : snapshot.committed_frames) {
    if (frame.timestamp_ns <= 0 ||
        frame.odom_frame != archive.provenance.frames.odom ||
        frame.base_frame != archive.provenance.frames.base ||
        !unique_frames.emplace(frame.keyframe_id, frame.timestamp_ns).second ||
        snapshot.trajectory->T_map_base_by_keyframe.count(frame.keyframe_id) !=
            1U ||
        !validatePose(frame.T_odom_base).isOk()) {
      return mapIoError(ErrorCode::InvalidData, "validate",
                        "archive contains an invalid committed keyframe");
    }
    if (!validatePose(
             snapshot.trajectory->T_map_base_by_keyframe.at(frame.keyframe_id))
             .isOk()) {
      return mapIoError(ErrorCode::InvalidData, "validate",
                        "archive trajectory contains an invalid pose");
    }
  }
  if (snapshot.session_state.accepted_frames <
      snapshot.committed_frames.size()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "accepted frame count is smaller than the trajectory");
  }
  if (snapshot.map->points.points.empty() ||
      !validatePointCloud(snapshot.map->points).isOk()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "3D map must contain only finite points");
  }
  const OccupancyGrid2D& grid = *snapshot.occupancy;
  if (!std::isfinite(grid.resolution_m) || grid.resolution_m <= 0.0 ||
      grid.width == 0U || grid.height == 0U ||
      static_cast<std::size_t>(grid.width) >
          std::numeric_limits<std::size_t>::max() /
              static_cast<std::size_t>(grid.height) ||
      grid.cells.size() != static_cast<std::size_t>(grid.width) * grid.height ||
      !validatePose(grid.origin).isOk()) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "occupancy map geometry is invalid");
  }
  if (std::any_of(grid.cells.begin(), grid.cells.end(),
                  [](std::int8_t cell) { return cell < -1 || cell > 100; })) {
    return mapIoError(ErrorCode::InvalidData, "validate",
                      "occupancy cells must be in [-1, 100]");
  }
  return Status::okStatus();
}

Status syncPath(const std::filesystem::path& path, bool directory) {
  const int flags = directory ? O_RDONLY | O_DIRECTORY : O_RDONLY;
  const int descriptor = ::open(path.c_str(), flags);
  if (descriptor < 0) {
    return mapIoError(ErrorCode::DependencyFailure, "fsync",
                      systemMessage("cannot open " + path.string()));
  }
  const int result = ::fsync(descriptor);
  const int saved_errno = errno;
  static_cast<void>(::close(descriptor));
  if (result != 0) {
    errno = saved_errno;
    return mapIoError(ErrorCode::DependencyFailure, "fsync",
                      systemMessage("cannot sync " + path.string()));
  }
  return Status::okStatus();
}

Status finishFile(std::ofstream& output, const std::filesystem::path& path) {
  output.flush();
  if (!output.good()) {
    return mapIoError(ErrorCode::DependencyFailure, "write",
                      "failed to write " + path.string());
  }
  output.close();
  if (output.fail()) {
    return mapIoError(ErrorCode::DependencyFailure, "write",
                      "failed to close " + path.string());
  }
  return syncPath(path, false);
}

Status writePcd(const std::filesystem::path& path, const MapRevision& map) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output.is_open()) {
    return mapIoError(ErrorCode::DependencyFailure, "writePcd",
                      "cannot create " + path.string());
  }
  output << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\n"
         << "FIELDS x y z intensity\n"
         << "SIZE 4 4 4 4\n"
         << "TYPE F F F F\n"
         << "COUNT 1 1 1 1\n"
         << "WIDTH " << map.points.points.size() << "\n"
         << "HEIGHT 1\n"
         << "VIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << map.points.points.size() << "\n"
         << "DATA ascii\n"
         << std::setprecision(std::numeric_limits<float>::max_digits10);
  for (const PointXYZI& point : map.points.points) {
    output << point.x << ' ' << point.y << ' ' << point.z << ' '
           << point.intensity << '\n';
  }
  return finishFile(output, path);
}

std::uint8_t occupancyPixel(std::int8_t cell) {
  if (cell < 0) return 205U;
  const double scaled = 254.0 - (static_cast<double>(cell) * 254.0 / 100.0);
  return static_cast<std::uint8_t>(std::lround(scaled));
}

std::int8_t pixelOccupancy(std::uint8_t pixel) {
  if (pixel == 205U) return -1;
  const double scaled = (254.0 - static_cast<double>(pixel)) * 100.0 / 254.0;
  return static_cast<std::int8_t>(
      std::clamp<long>(std::lround(scaled), 0L, 100L));
}

Status writePgm(const std::filesystem::path& path,
                const OccupancyGrid2D& grid) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output.is_open()) {
    return mapIoError(ErrorCode::DependencyFailure, "writePgm",
                      "cannot create " + path.string());
  }
  output << "P5\n" << grid.width << ' ' << grid.height << "\n255\n";
  for (std::uint32_t image_row = 0; image_row < grid.height; ++image_row) {
    const std::uint32_t grid_row = grid.height - image_row - 1U;
    for (std::uint32_t column = 0; column < grid.width; ++column) {
      const std::size_t index =
          static_cast<std::size_t>(grid_row) * grid.width + column;
      const std::uint8_t pixel = occupancyPixel(grid.cells[index]);
      output.write(reinterpret_cast<const char*>(&pixel), 1);
    }
  }
  return finishFile(output, path);
}

double yawFromQuaternion(const Eigen::Quaterniond& quaternion) {
  return std::atan2(
      2.0 * (quaternion.w() * quaternion.z() + quaternion.x() * quaternion.y()),
      1.0 - 2.0 * (quaternion.y() * quaternion.y() +
                   quaternion.z() * quaternion.z()));
}

Status writeMapYaml(const std::filesystem::path& path,
                    const OccupancyGrid2D& grid) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output.is_open()) {
    return mapIoError(ErrorCode::DependencyFailure, "writeMapYaml",
                      "cannot create " + path.string());
  }
  output << std::setprecision(std::numeric_limits<double>::max_digits10)
         << "image: map.pgm\n"
         << "mode: trinary\n"
         << "resolution: " << grid.resolution_m << "\n"
         << "origin: [" << grid.origin.t.x() << ", " << grid.origin.t.y()
         << ", " << yawFromQuaternion(grid.origin.q) << "]\n"
         << "negate: 0\n"
         << "occupied_thresh: 0.65\n"
         << "free_thresh: 0.196\n";
  return finishFile(output, path);
}

void writePoseCsv(std::ostream& output, const Pose3D& pose) {
  output << ',' << pose.t.x() << ',' << pose.t.y() << ',' << pose.t.z() << ','
         << pose.q.w() << ',' << pose.q.x() << ',' << pose.q.y() << ','
         << pose.q.z();
}

Status writeTrajectory(const std::filesystem::path& path,
                       const EngineOutputSnapshot& snapshot) {
  std::vector<const LocalMapFrame*> frames;
  frames.reserve(snapshot.committed_frames.size());
  for (const LocalMapFrame& frame : snapshot.committed_frames) {
    frames.push_back(&frame);
  }
  std::sort(frames.begin(), frames.end(),
            [](const auto* first, const auto* second) {
              return first->timestamp_ns < second->timestamp_ns;
            });

  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output.is_open()) {
    return mapIoError(ErrorCode::DependencyFailure, "writeTrajectory",
                      "cannot create " + path.string());
  }
  output << "keyframe_id,timestamp_ns,map_tx,map_ty,map_tz,map_qw,map_qx,"
            "map_qy,map_qz,odom_tx,odom_ty,odom_tz,odom_qw,odom_qx,odom_qy,"
            "odom_qz\n"
         << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (const LocalMapFrame* frame : frames) {
    output << frame->keyframe_id << ',' << frame->timestamp_ns;
    writePoseCsv(output, snapshot.trajectory->T_map_base_by_keyframe.at(
                             frame->keyframe_id));
    writePoseCsv(output, frame->T_odom_base);
    output << '\n';
  }
  return finishFile(output, path);
}

Result<std::string> sha256File(const std::filesystem::path& path) {
  using Context = std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)>;
  Context context(EVP_MD_CTX_new(), &EVP_MD_CTX_free);
  if (!context ||
      EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) != 1) {
    return Result<std::string>::failure(mapIoError(
        ErrorCode::DependencyFailure, "sha256", "cannot initialize SHA-256"));
  }
  std::ifstream input(path, std::ios::binary);
  if (!input.is_open()) {
    return Result<std::string>::failure(
        mapIoError(ErrorCode::DependencyFailure, "sha256",
                   "cannot open " + path.string()));
  }
  std::array<char, 64 * 1024> buffer{};
  while (input.good()) {
    input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = input.gcount();
    if (count > 0 && EVP_DigestUpdate(context.get(), buffer.data(),
                                      static_cast<std::size_t>(count)) != 1) {
      return Result<std::string>::failure(mapIoError(
          ErrorCode::DependencyFailure, "sha256", "cannot update SHA-256"));
    }
  }
  if (!input.eof()) {
    return Result<std::string>::failure(
        mapIoError(ErrorCode::DependencyFailure, "sha256",
                   "cannot read " + path.string()));
  }
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int digest_size = 0;
  if (EVP_DigestFinal_ex(context.get(), digest.data(), &digest_size) != 1) {
    return Result<std::string>::failure(mapIoError(
        ErrorCode::DependencyFailure, "sha256", "cannot finalize SHA-256"));
  }
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  for (unsigned int index = 0; index < digest_size; ++index) {
    result << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  return Result<std::string>::success(result.str());
}

Result<std::string> sha256Text(const std::string& value) {
  std::array<unsigned char, EVP_MAX_MD_SIZE> digest{};
  unsigned int digest_size = 0;
  if (EVP_Digest(value.data(), value.size(), digest.data(), &digest_size,
                 EVP_sha256(), nullptr) != 1) {
    return Result<std::string>::failure(
        mapIoError(ErrorCode::DependencyFailure, "sha256",
                   "cannot hash parameter summary"));
  }
  std::ostringstream result;
  result << std::hex << std::setfill('0');
  for (unsigned int index = 0; index < digest_size; ++index) {
    result << std::setw(2) << static_cast<unsigned int>(digest[index]);
  }
  return Result<std::string>::success(result.str());
}

Json poseJson(const Pose3D& pose) {
  return {{"translation", {pose.t.x(), pose.t.y(), pose.t.z()}},
          {"quaternion", {pose.q.w(), pose.q.x(), pose.q.y(), pose.q.z()}}};
}

Result<Pose3D> poseFromJson(const Json& json, const char* name) {
  try {
    const auto translation = json.at("translation").get<std::vector<double>>();
    const auto quaternion = json.at("quaternion").get<std::vector<double>>();
    if (translation.size() != 3U || quaternion.size() != 4U) {
      throw std::runtime_error("wrong vector length");
    }
    Pose3D pose;
    pose.t = Eigen::Vector3d(translation[0], translation[1], translation[2]);
    pose.q = Eigen::Quaterniond(quaternion[0], quaternion[1], quaternion[2],
                                quaternion[3]);
    if (!validatePose(pose).isOk()) {
      throw std::runtime_error("invalid pose");
    }
    return Result<Pose3D>::success(std::move(pose));
  } catch (const std::exception& exception) {
    return Result<Pose3D>::failure(
        mapIoError(ErrorCode::InvalidData, "parseSession",
                   std::string(name) + " is invalid: " + exception.what()));
  }
}

Json parameterValues(const MapArchive& archive) {
  Json parameters = Json::object();
  for (const auto& [name, value] : archive.provenance.parameter_summary) {
    parameters[name] = value;
  }
  return parameters;
}

Json sessionJson(const MapArchive& archive,
                 const std::map<std::string, std::string>& hashes,
                 const Json& parameters, const std::string& parameter_hash) {
  const EngineOutputSnapshot& snapshot = archive.snapshot;
  const SessionState& state = snapshot.session_state;
  const FrameNames& frames = archive.provenance.frames;
  const PluginClassIds& plugins = archive.provenance.plugins;
  return {
      {"format_version", kFormatVersion},
      {"frames",
       {{"map", frames.map},
        {"odom", frames.odom},
        {"base", frames.base},
        {"lidar", frames.lidar},
        {"imu", frames.imu}}},
      {"revisions",
       {{"trajectory", snapshot.trajectory->revision_id},
        {"map", snapshot.map->revision_id}}},
      {"plugins",
       {{"source", plugins.source},
        {"detector", plugins.detector},
        {"registration", plugins.registration},
        {"backend", plugins.backend},
        {"global_map", plugins.global_map},
        {"projection", plugins.projection}}},
      {"parameters", {{"sha256", parameter_hash}, {"values", parameters}}},
      {"counts",
       {{"keyframes", snapshot.committed_frames.size()},
        {"constraints", state.loop_constraints},
        {"map_points", snapshot.map->points.points.size()},
        {"occupancy_cells", snapshot.occupancy->cells.size()}}},
      {"session_state",
       {{"accepted_frames", state.accepted_frames},
        {"late_frame_dropped", state.late_frame_dropped},
        {"duplicate_frames_rejected", state.duplicate_frames_rejected},
        {"loop_constraints", state.loop_constraints}}},
      {"occupancy",
       {{"resolution", snapshot.occupancy->resolution_m},
        {"width", snapshot.occupancy->width},
        {"height", snapshot.occupancy->height},
        {"origin", poseJson(snapshot.occupancy->origin)}}},
      {"sha256", hashes},
  };
}

Status writeSession(const std::filesystem::path& path,
                    const MapArchive& archive,
                    const std::map<std::string, std::string>& hashes) {
  const Json parameters = parameterValues(archive);
  auto parameter_hash = sha256Text(parameters.dump());
  if (!parameter_hash.ok()) return parameter_hash.status;
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output.is_open()) {
    return mapIoError(ErrorCode::DependencyFailure, "writeSession",
                      "cannot create " + path.string());
  }
  output
      << sessionJson(archive, hashes, parameters, *parameter_hash.value).dump(2)
      << '\n';
  return finishFile(output, path);
}

std::filesystem::path temporaryPath(const std::filesystem::path& destination) {
  static std::atomic<std::uint64_t> sequence{0};
  return destination.parent_path() /
         (destination.filename().string() + ".tmp." +
          std::to_string(::getpid()) + "." +
          std::to_string(sequence.fetch_add(1, std::memory_order_relaxed)));
}

Status exchangeDirectories(const std::filesystem::path& first,
                           const std::filesystem::path& second) {
  const long result = ::syscall(SYS_renameat2, AT_FDCWD, first.c_str(),
                                AT_FDCWD, second.c_str(), RENAME_EXCHANGE);
  if (result != 0) {
    return mapIoError(
        ErrorCode::DependencyFailure, "rename",
        systemMessage("cannot atomically replace " + first.string()));
  }
  return Status::okStatus();
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> fields;
  std::size_t begin = 0;
  while (begin <= line.size()) {
    const std::size_t end = line.find(',', begin);
    fields.push_back(line.substr(begin, end - begin));
    if (end == std::string::npos) break;
    begin = end + 1;
  }
  return fields;
}

Pose3D csvPose(const std::vector<std::string>& fields, std::size_t offset) {
  Pose3D pose;
  pose.t = Eigen::Vector3d(std::stod(fields.at(offset)),
                           std::stod(fields.at(offset + 1)),
                           std::stod(fields.at(offset + 2)));
  pose.q = Eigen::Quaterniond(
      std::stod(fields.at(offset + 3)), std::stod(fields.at(offset + 4)),
      std::stod(fields.at(offset + 5)), std::stod(fields.at(offset + 6)));
  return pose;
}

Result<std::pair<std::vector<LocalMapFrame>, TrajectoryRevision>>
readTrajectory(const std::filesystem::path& path, const FrameNames& frames,
               RevisionId revision) {
  try {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) throw std::runtime_error("cannot open file");
    std::string line;
    if (!std::getline(input, line) ||
        line !=
            "keyframe_id,timestamp_ns,map_tx,map_ty,map_tz,map_qw,map_qx,"
            "map_qy,map_qz,odom_tx,odom_ty,odom_tz,odom_qw,odom_qx,odom_qy,"
            "odom_qz") {
      throw std::runtime_error("CSV header is invalid");
    }
    std::vector<LocalMapFrame> committed;
    TrajectoryRevision trajectory;
    trajectory.revision_id = revision;
    while (std::getline(input, line)) {
      if (line.empty()) continue;
      const auto fields = splitCsv(line);
      if (fields.size() != 16U) {
        throw std::runtime_error("CSV row has the wrong field count");
      }
      LocalMapFrame frame;
      frame.keyframe_id = std::stoull(fields[0]);
      frame.timestamp_ns = std::stoll(fields[1]);
      frame.odom_frame = frames.odom;
      frame.base_frame = frames.base;
      frame.cloud_frame = frames.lidar;
      const Pose3D map_pose = csvPose(fields, 2);
      frame.T_odom_base = csvPose(fields, 9);
      if (frame.timestamp_ns <= 0 || !validatePose(map_pose).isOk() ||
          !validatePose(frame.T_odom_base).isOk() ||
          !trajectory.T_map_base_by_keyframe
               .emplace(frame.keyframe_id, map_pose)
               .second) {
        throw std::runtime_error("CSV row contains invalid keyframe data");
      }
      committed.push_back(std::move(frame));
    }
    if (committed.empty()) throw std::runtime_error("trajectory is empty");
    return Result<std::pair<std::vector<LocalMapFrame>, TrajectoryRevision>>::
        success({std::move(committed), std::move(trajectory)});
  } catch (const std::exception& exception) {
    return Result<std::pair<std::vector<LocalMapFrame>, TrajectoryRevision>>::
        failure(mapIoError(ErrorCode::InvalidData, "readTrajectory",
                           exception.what()));
  }
}

Result<PointCloud> readPcd(const std::filesystem::path& path,
                           std::size_t expected_points) {
  try {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) throw std::runtime_error("cannot open file");
    std::string line;
    std::size_t declared_points = 0;
    bool data = false;
    while (std::getline(input, line)) {
      if (line.rfind("POINTS ", 0) == 0) {
        declared_points = std::stoull(line.substr(7));
      }
      if (line == "DATA ascii") {
        data = true;
        break;
      }
    }
    if (!data || declared_points == 0U || declared_points != expected_points ||
        declared_points > std::filesystem::file_size(path)) {
      throw std::runtime_error("PCD header or point count is invalid");
    }
    PointCloud cloud;
    cloud.points.reserve(declared_points);
    PointXYZI point;
    while (input >> point.x >> point.y >> point.z >> point.intensity) {
      cloud.points.push_back(point);
    }
    if (cloud.points.size() != declared_points ||
        !validatePointCloud(cloud).isOk()) {
      throw std::runtime_error("PCD data is invalid");
    }
    return Result<PointCloud>::success(std::move(cloud));
  } catch (const std::exception& exception) {
    return Result<PointCloud>::failure(
        mapIoError(ErrorCode::InvalidData, "readPcd", exception.what()));
  }
}

std::string readPgmToken(std::istream& input) {
  std::string token;
  char character = '\0';
  while (input.get(character)) {
    if (character == '#') {
      input.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
      continue;
    }
    if (!std::isspace(static_cast<unsigned char>(character))) {
      token.push_back(character);
      break;
    }
  }
  while (input.get(character)) {
    if (std::isspace(static_cast<unsigned char>(character))) break;
    token.push_back(character);
  }
  return token;
}

Result<std::vector<std::int8_t>> readPgm(const std::filesystem::path& path,
                                         std::uint32_t expected_width,
                                         std::uint32_t expected_height) {
  try {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) throw std::runtime_error("cannot open file");
    const std::string magic = readPgmToken(input);
    const std::uint64_t width = std::stoull(readPgmToken(input));
    const std::uint64_t height = std::stoull(readPgmToken(input));
    const std::uint64_t maximum = std::stoull(readPgmToken(input));
    if (magic != "P5" || width != expected_width || height != expected_height ||
        maximum != 255U || width == 0U || height == 0U ||
        width > std::numeric_limits<std::size_t>::max() / height) {
      throw std::runtime_error("PGM header is invalid");
    }
    const std::size_t count = static_cast<std::size_t>(width * height);
    std::vector<std::uint8_t> pixels(count);
    input.read(reinterpret_cast<char*>(pixels.data()),
               static_cast<std::streamsize>(pixels.size()));
    if (input.gcount() != static_cast<std::streamsize>(pixels.size())) {
      throw std::runtime_error("PGM pixel data is truncated");
    }
    std::vector<std::int8_t> cells(count);
    for (std::uint32_t image_row = 0; image_row < expected_height;
         ++image_row) {
      const std::uint32_t grid_row = expected_height - image_row - 1U;
      for (std::uint32_t column = 0; column < expected_width; ++column) {
        const std::size_t image_index =
            static_cast<std::size_t>(image_row) * expected_width + column;
        const std::size_t grid_index =
            static_cast<std::size_t>(grid_row) * expected_width + column;
        cells[grid_index] = pixelOccupancy(pixels[image_index]);
      }
    }
    return Result<std::vector<std::int8_t>>::success(std::move(cells));
  } catch (const std::exception& exception) {
    return Result<std::vector<std::int8_t>>::failure(
        mapIoError(ErrorCode::InvalidData, "readPgm", exception.what()));
  }
}

Result<Json> readSession(const std::filesystem::path& path) {
  try {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) throw std::runtime_error("cannot open file");
    Json session;
    input >> session;
    if (session.at("format_version").get<int>() != kFormatVersion) {
      return Result<Json>::failure(
          mapIoError(ErrorCode::InvalidData, "readSession",
                     "unsupported session format_version"));
    }
    return Result<Json>::success(std::move(session));
  } catch (const std::exception& exception) {
    return Result<Json>::failure(mapIoError(
        ErrorCode::InvalidData, "readSession",
        std::string("session.json is invalid: ") + exception.what()));
  }
}

}  // namespace

Status saveMapArchive(const std::filesystem::path& absolute_path,
                      const MapArchive& archive) {
  if (!absolute_path.is_absolute() || absolute_path.filename().empty()) {
    return mapIoError(ErrorCode::InvalidConfig, "save",
                      "map archive path must be an absolute directory path");
  }
  if (const Status status = validateArchive(archive); !status.isOk()) {
    return status;
  }

  const std::filesystem::path destination = absolute_path.lexically_normal();
  const std::filesystem::path parent = destination.parent_path();
  std::error_code filesystem_error;
  if (!std::filesystem::is_directory(parent, filesystem_error) ||
      filesystem_error) {
    return mapIoError(ErrorCode::DependencyFailure, "save",
                      "map archive parent directory does not exist");
  }
  if (std::filesystem::exists(destination, filesystem_error) &&
      (!std::filesystem::is_directory(destination, filesystem_error) ||
       filesystem_error)) {
    return mapIoError(ErrorCode::InvalidConfig, "save",
                      "map archive destination is not a directory");
  }

  const std::filesystem::path temporary = temporaryPath(destination);
  if (!std::filesystem::create_directory(temporary, filesystem_error) ||
      filesystem_error) {
    return mapIoError(ErrorCode::DependencyFailure, "save",
                      "cannot create map archive staging directory");
  }
  bool temporary_owned = true;
  const auto cleanup = [&]() {
    if (!temporary_owned) return;
    std::error_code ignored;
    std::filesystem::remove_all(temporary, ignored);
  };
  const auto fail = [&](const Status& status) {
    cleanup();
    return status;
  };

  if (Status status = writePcd(temporary / kPcdFile, *archive.snapshot.map);
      !status.isOk()) {
    return fail(status);
  }
  if (Status status =
          writePgm(temporary / kPgmFile, *archive.snapshot.occupancy);
      !status.isOk()) {
    return fail(status);
  }
  if (Status status =
          writeMapYaml(temporary / kYamlFile, *archive.snapshot.occupancy);
      !status.isOk()) {
    return fail(status);
  }
  if (Status status =
          writeTrajectory(temporary / kTrajectoryFile, archive.snapshot);
      !status.isOk()) {
    return fail(status);
  }

  std::map<std::string, std::string> hashes;
  for (const char* filename : kHashedPayloads) {
    auto hash = sha256File(temporary / filename);
    if (!hash.ok()) return fail(hash.status);
    hashes.emplace(filename, std::move(*hash.value));
  }
  if (Status status = writeSession(temporary / kSessionFile, archive, hashes);
      !status.isOk()) {
    return fail(status);
  }
  if (Status status = syncPath(temporary, true); !status.isOk()) {
    return fail(status);
  }

  const bool replacing = std::filesystem::exists(destination, filesystem_error);
  if (filesystem_error) {
    return fail(mapIoError(ErrorCode::DependencyFailure, "save",
                           "cannot inspect map archive destination"));
  }
  if (replacing) {
    if (Status status = exchangeDirectories(destination, temporary);
        !status.isOk()) {
      return fail(status);
    }
    if (Status status = syncPath(parent, true); !status.isOk()) {
      static_cast<void>(exchangeDirectories(destination, temporary));
      static_cast<void>(syncPath(parent, true));
      return fail(status);
    }
    temporary_owned = false;
    std::filesystem::remove_all(temporary, filesystem_error);
  } else {
    std::filesystem::rename(temporary, destination, filesystem_error);
    if (filesystem_error) {
      return fail(mapIoError(ErrorCode::DependencyFailure, "rename",
                             "cannot install map archive atomically"));
    }
    temporary_owned = false;
    if (Status status = syncPath(parent, true); !status.isOk()) {
      return status;
    }
  }
  return Status::okStatus();
}

Result<MapArchive> loadMapArchive(const std::filesystem::path& absolute_path) {
  if (!absolute_path.is_absolute() || absolute_path.filename().empty()) {
    return Result<MapArchive>::failure(
        mapIoError(ErrorCode::InvalidConfig, "load",
                   "map archive path must be an absolute directory path"));
  }
  const std::filesystem::path directory = absolute_path.lexically_normal();
  std::error_code filesystem_error;
  if (!std::filesystem::is_directory(directory, filesystem_error) ||
      filesystem_error) {
    return Result<MapArchive>::failure(mapIoError(
        ErrorCode::InvalidData, "load", "map archive directory is missing"));
  }
  for (const char* filename :
       {kPcdFile, kPgmFile, kYamlFile, kTrajectoryFile, kSessionFile}) {
    const auto path = directory / filename;
    if (!std::filesystem::is_regular_file(path, filesystem_error) ||
        filesystem_error || std::filesystem::file_size(path) == 0U) {
      return Result<MapArchive>::failure(mapIoError(
          ErrorCode::InvalidData, "load",
          std::string("map archive file is missing or empty: ") + filename));
    }
  }

  auto session_result = readSession(directory / kSessionFile);
  if (!session_result.ok()) {
    return Result<MapArchive>::failure(session_result.status);
  }
  const Json& session = *session_result.value;
  try {
    for (const char* filename : kHashedPayloads) {
      auto actual = sha256File(directory / filename);
      if (!actual.ok()) return Result<MapArchive>::failure(actual.status);
      const std::string expected =
          session.at("sha256").at(filename).get<std::string>();
      if (*actual.value != expected) {
        return Result<MapArchive>::failure(
            mapIoError(ErrorCode::InvalidData, "load",
                       std::string("sha256 mismatch for ") + filename));
      }
    }
    const Json& parameters = session.at("parameters").at("values");
    auto parameter_hash = sha256Text(parameters.dump());
    if (!parameter_hash.ok()) {
      return Result<MapArchive>::failure(parameter_hash.status);
    }
    if (*parameter_hash.value !=
        session.at("parameters").at("sha256").get<std::string>()) {
      return Result<MapArchive>::failure(mapIoError(
          ErrorCode::InvalidData, "load", "parameter sha256 mismatch"));
    }

    MapArchive archive;
    const Json& frames = session.at("frames");
    archive.provenance.frames = {
        frames.at("map").get<std::string>(),
        frames.at("odom").get<std::string>(),
        frames.at("base").get<std::string>(),
        frames.at("lidar").get<std::string>(),
        frames.at("imu").get<std::string>(),
    };
    const Json& plugins = session.at("plugins");
    archive.provenance.plugins = {
        plugins.at("source").get<std::string>(),
        plugins.at("detector").get<std::string>(),
        plugins.at("registration").get<std::string>(),
        plugins.at("backend").get<std::string>(),
        plugins.at("global_map").get<std::string>(),
        plugins.at("projection").get<std::string>(),
    };
    for (const auto& item : parameters.items()) {
      archive.provenance.parameter_summary.emplace_back(
          item.key(), item.value().get<std::string>());
    }

    const RevisionId trajectory_revision =
        session.at("revisions").at("trajectory").get<RevisionId>();
    const RevisionId map_revision =
        session.at("revisions").at("map").get<RevisionId>();
    if (trajectory_revision != map_revision) {
      throw std::runtime_error("session revisions are inconsistent");
    }
    auto trajectory =
        readTrajectory(directory / kTrajectoryFile, archive.provenance.frames,
                       trajectory_revision);
    if (!trajectory.ok()) return Result<MapArchive>::failure(trajectory.status);
    archive.snapshot.committed_frames = std::move(trajectory.value->first);
    archive.snapshot.trajectory = std::move(trajectory.value->second);

    const std::size_t point_count =
        session.at("counts").at("map_points").get<std::size_t>();
    auto cloud = readPcd(directory / kPcdFile, point_count);
    if (!cloud.ok()) return Result<MapArchive>::failure(cloud.status);
    MapRevision map;
    map.revision_id = map_revision;
    map.frame_id = archive.provenance.frames.map;
    map.points = std::move(*cloud.value);
    archive.snapshot.map = std::move(map);

    const YAML::Node yaml = YAML::LoadFile((directory / kYamlFile).string());
    if (yaml["image"].as<std::string>() != kPgmFile ||
        yaml["resolution"].as<double>() !=
            session.at("occupancy").at("resolution").get<double>()) {
      throw std::runtime_error("map.yaml does not match session metadata");
    }
    OccupancyGrid2D occupancy;
    occupancy.revision_id = map_revision;
    occupancy.frame_id = archive.provenance.frames.map;
    occupancy.resolution_m =
        session.at("occupancy").at("resolution").get<double>();
    occupancy.width = session.at("occupancy").at("width").get<std::uint32_t>();
    occupancy.height =
        session.at("occupancy").at("height").get<std::uint32_t>();
    auto origin =
        poseFromJson(session.at("occupancy").at("origin"), "occupancy origin");
    if (!origin.ok()) return Result<MapArchive>::failure(origin.status);
    occupancy.origin = std::move(*origin.value);
    auto cells =
        readPgm(directory / kPgmFile, occupancy.width, occupancy.height);
    if (!cells.ok()) return Result<MapArchive>::failure(cells.status);
    occupancy.cells = std::move(*cells.value);
    archive.snapshot.occupancy = std::move(occupancy);

    const Json& state = session.at("session_state");
    archive.snapshot.session_state.accepted_frames =
        state.at("accepted_frames").get<std::size_t>();
    archive.snapshot.session_state.late_frame_dropped =
        state.at("late_frame_dropped").get<std::size_t>();
    archive.snapshot.session_state.duplicate_frames_rejected =
        state.at("duplicate_frames_rejected").get<std::size_t>();
    archive.snapshot.session_state.loop_constraints =
        state.at("loop_constraints").get<std::size_t>();
    archive.snapshot.session_state.trajectory_revision = trajectory_revision;
    archive.snapshot.session_state.map_revision = map_revision;
    archive.snapshot.graph_dirty = false;

    if (session.at("counts").at("keyframes").get<std::size_t>() !=
            archive.snapshot.committed_frames.size() ||
        session.at("counts").at("occupancy_cells").get<std::size_t>() !=
            archive.snapshot.occupancy->cells.size()) {
      throw std::runtime_error("session counts do not match payload files");
    }
    if (const Status status = validateArchive(archive); !status.isOk()) {
      return Result<MapArchive>::failure(status);
    }
    return Result<MapArchive>::success(std::move(archive));
  } catch (const std::exception& exception) {
    return Result<MapArchive>::failure(mapIoError(
        ErrorCode::InvalidData, "load",
        std::string("map archive metadata is invalid: ") + exception.what()));
  }
}

}  // namespace zkyd::slam_node
