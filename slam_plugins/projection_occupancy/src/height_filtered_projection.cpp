#include "zkyd_mola/projection_occupancy/height_filtered_projection.hpp"

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
#include <pluginlib/class_list_macros.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace zkyd {
namespace {

Status error(ErrorCode code, const char* operation, std::string message) {
  return Status::error(code, "height_filtered_projection", operation,
                       std::move(message));
}

}  // namespace

struct HeightFilteredProjection::Impl {
  mutable std::mutex mutex;
  bool configured = false;
  bool active = false;
  double resolution_m = 0.05;
  double min_height_m = -0.2;
  double max_height_m = 1.5;
  std::int64_t occupied_value = 100;
  ModuleHealth module_health;
};

HeightFilteredProjection::HeightFilteredProjection()
    : impl_(std::make_unique<Impl>()) {}
HeightFilteredProjection::~HeightFilteredProjection() = default;

Status HeightFilteredProjection::configure(const ParameterMap& parameters) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->active) {
    return error(ErrorCode::InvalidState, "configure",
                 "cannot configure active projection");
  }
  double resolution = 0.05;
  double min_height = -0.2;
  double max_height = 1.5;
  std::int64_t occupied_value = 100;
  const auto read_double = [&](const char* name, double& destination) {
    const auto iterator = parameters.find(name);
    if (iterator == parameters.end()) return true;
    const auto* value = std::get_if<double>(&iterator->second);
    if (value == nullptr) return false;
    destination = *value;
    return true;
  };
  const auto occupied_iterator = parameters.find("occupied_value");
  if (!read_double("resolution_m", resolution) ||
      !read_double("min_height_m", min_height) ||
      !read_double("max_height_m", max_height) ||
      (occupied_iterator != parameters.end() &&
       std::get_if<std::int64_t>(&occupied_iterator->second) == nullptr)) {
    return error(ErrorCode::InvalidConfig, "configure",
                 "projection parameter type mismatch");
  }
  if (occupied_iterator != parameters.end()) {
    occupied_value = std::get<std::int64_t>(occupied_iterator->second);
  }
  if (!std::isfinite(resolution) || resolution <= 0.0 ||
      !std::isfinite(min_height) || !std::isfinite(max_height) ||
      min_height > max_height || occupied_value < 1 || occupied_value > 100) {
    return error(ErrorCode::InvalidConfig, "configure",
                 "invalid projection parameters");
  }
  impl_->resolution_m = resolution;
  impl_->min_height_m = min_height;
  impl_->max_height_m = max_height;
  impl_->occupied_value = occupied_value;
  impl_->configured = true;
  return Status::okStatus();
}

Status HeightFilteredProjection::resetSession() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "resetSession",
                 "projection must be configured and inactive");
  }
  impl_->module_health = ModuleHealth{};
  return Status::okStatus();
}

Status HeightFilteredProjection::start() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->configured || impl_->active) {
    return error(ErrorCode::InvalidState, "start",
                 "projection cannot be started");
  }
  impl_->active = true;
  return Status::okStatus();
}

Status HeightFilteredProjection::stop() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return error(ErrorCode::InvalidState, "stop", "projection is not active");
  }
  impl_->active = false;
  return Status::okStatus();
}

ModuleHealth HeightFilteredProjection::health() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->module_health;
}

Result<OccupancyGrid2D> HeightFilteredProjection::project(
    const MapRevision& map) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->active) {
    return Result<OccupancyGrid2D>::failure(
        error(ErrorCode::InvalidState, "project", "projection is not active"));
  }
  if (map.frame_id.empty()) {
    return Result<OccupancyGrid2D>::failure(
        error(ErrorCode::InvalidData, "project", "map frame is empty"));
  }
  if (const Status status = validatePointCloud(map.points); !status.isOk()) {
    return Result<OccupancyGrid2D>::failure(
        error(status.code, "project", status.message));
  }

  std::vector<const PointXYZI*> filtered;
  filtered.reserve(map.points.points.size());
  for (const PointXYZI& point : map.points.points) {
    if (point.z >= impl_->min_height_m && point.z <= impl_->max_height_m) {
      filtered.push_back(&point);
    }
  }

  OccupancyGrid2D grid;
  grid.revision_id = map.revision_id;
  grid.frame_id = map.frame_id;
  grid.resolution_m = impl_->resolution_m;
  if (filtered.empty()) {
    return Result<OccupancyGrid2D>::success(std::move(grid));
  }

  double min_x = filtered.front()->x;
  double max_x = filtered.front()->x;
  double min_y = filtered.front()->y;
  double max_y = filtered.front()->y;
  for (const PointXYZI* point : filtered) {
    min_x = std::min(min_x, static_cast<double>(point->x));
    max_x = std::max(max_x, static_cast<double>(point->x));
    min_y = std::min(min_y, static_cast<double>(point->y));
    max_y = std::max(max_y, static_cast<double>(point->y));
  }
  const double origin_x =
      std::floor(min_x / impl_->resolution_m) * impl_->resolution_m;
  const double origin_y =
      std::floor(min_y / impl_->resolution_m) * impl_->resolution_m;
  const double width =
      std::floor((max_x - origin_x) / impl_->resolution_m) + 1.0;
  const double height =
      std::floor((max_y - origin_y) / impl_->resolution_m) + 1.0;
  if (!std::isfinite(width) || !std::isfinite(height) || width <= 0.0 ||
      height <= 0.0 ||
      width > static_cast<double>(std::numeric_limits<std::uint32_t>::max()) ||
      height > static_cast<double>(std::numeric_limits<std::uint32_t>::max())) {
    return Result<OccupancyGrid2D>::failure(
        error(ErrorCode::InvalidData, "project", "grid dimensions overflow"));
  }
  grid.width = static_cast<std::uint32_t>(width);
  grid.height = static_cast<std::uint32_t>(height);
  if (grid.height != 0U &&
      grid.width > std::numeric_limits<std::size_t>::max() / grid.height) {
    return Result<OccupancyGrid2D>::failure(
        error(ErrorCode::InvalidData, "project", "grid storage overflow"));
  }
  grid.origin.t = Eigen::Vector3d(origin_x, origin_y, 0.0);
  grid.cells.assign(static_cast<std::size_t>(grid.width) * grid.height,
                    std::int8_t{-1});
  for (const PointXYZI* point : filtered) {
    const auto x = static_cast<std::uint32_t>(
        std::floor((point->x - origin_x) / impl_->resolution_m));
    const auto y = static_cast<std::uint32_t>(
        std::floor((point->y - origin_y) / impl_->resolution_m));
    if (x < grid.width && y < grid.height) {
      grid.cells[static_cast<std::size_t>(y) * grid.width + x] =
          static_cast<std::int8_t>(impl_->occupied_value);
    }
  }
  return Result<OccupancyGrid2D>::success(std::move(grid));
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::HeightFilteredProjection,
                       zkyd::MapProjectionPlugin)
#endif
