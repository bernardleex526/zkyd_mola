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
  std::int64_t max_grid_cells = 16'000'000;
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
  std::int64_t max_grid_cells = 16'000'000;
  if (const auto item = parameters.find("max_grid_cells"); item != parameters.end()) {
    const auto* value = std::get_if<std::int64_t>(&item->second);
    if (!value || *value < 1 || *value > 100'000'000) {
      return error(ErrorCode::InvalidConfig, "configure", "invalid max_grid_cells");
    }
    max_grid_cells = *value;
  }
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
  impl_->max_grid_cells = max_grid_cells;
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

  // Only in-band returns can establish obstacle/free evidence for this 2D slice.
  // An out-of-band sensor origin cannot establish a full in-band segment.
  std::vector<const ScanObservation*> scans;
  if (map.observations) {
    for (const auto& scan : *map.observations) {
      if (!scan.origin.allFinite()) {
        return Result<OccupancyGrid2D>::failure(error(
            ErrorCode::InvalidData, "project", "observation origin is not finite"));
      }
      if (const auto status = validatePointCloud(scan.returns); !status.isOk()) {
        return Result<OccupancyGrid2D>::failure(status);
      }
      bool has_in_band_return = false;
      for (const auto& point : scan.returns.points) {
        if (point.z >= impl_->min_height_m && point.z <= impl_->max_height_m) {
          filtered.push_back(&point);
          has_in_band_return = true;
        }
      }
      if (has_in_band_return && scan.origin.z() >= impl_->min_height_m &&
          scan.origin.z() <= impl_->max_height_m) scans.push_back(&scan);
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
  for (const auto* scan : scans) {
    min_x = std::min(min_x, scan->origin.x());
    max_x = std::max(max_x, scan->origin.x());
    min_y = std::min(min_y, scan->origin.y());
    max_y = std::max(max_y, scan->origin.y());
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
  const auto cell_count = static_cast<std::size_t>(grid.width) * grid.height;
  if (cell_count > static_cast<std::size_t>(impl_->max_grid_cells)) {
    return Result<OccupancyGrid2D>::failure(error(
        ErrorCode::InvalidData, "project", "grid exceeds max_grid_cells"));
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
  // Occupied endpoints take priority over all clearing rays. Stop a ray at
  // the first occupied cell so a farther return cannot clear behind a wall.
  for (const auto* scan : scans) {
    const auto start_x = static_cast<std::int64_t>(std::floor((scan->origin.x() - origin_x) / grid.resolution_m));
    const auto start_y = static_cast<std::int64_t>(std::floor((scan->origin.y() - origin_y) / grid.resolution_m));
    for (const auto& point : scan->returns.points) {
      if (point.z < impl_->min_height_m || point.z > impl_->max_height_m) continue;
      const auto end_x = static_cast<std::int64_t>(std::floor((point.x - origin_x) / grid.resolution_m));
      const auto end_y = static_cast<std::int64_t>(std::floor((point.y - origin_y) / grid.resolution_m));
      auto x = start_x;
      auto y = start_y;
      // Traverse actual continuous ray/grid intersections, not cell centers.
      const double ray_x = (point.x - scan->origin.x()) / grid.resolution_m;
      const double ray_y = (point.y - scan->origin.y()) / grid.resolution_m;
      const double from_x = (scan->origin.x() - origin_x) / grid.resolution_m;
      const double from_y = (scan->origin.y() - origin_y) / grid.resolution_m;
      const std::int64_t sx = ray_x > 0 ? 1 : (ray_x < 0 ? -1 : 0);
      const std::int64_t sy = ray_y > 0 ? 1 : (ray_y < 0 ? -1 : 0);
      const double infinity = std::numeric_limits<double>::infinity();
      const double delta_x = sx ? 1.0 / std::abs(ray_x) : infinity;
      const double delta_y = sy ? 1.0 / std::abs(ray_y) : infinity;
      double next_x = sx ? (static_cast<double>(x + (sx > 0 ? 1 : 0)) - from_x) / ray_x : infinity;
      double next_y = sy ? (static_cast<double>(y + (sy > 0 ? 1 : 0)) - from_y) / ray_y : infinity;
      const auto occupied = [&](std::int64_t cx, std::int64_t cy) {
        return cx >= 0 && cy >= 0 && cx < grid.width && cy < grid.height &&
               grid.cells[static_cast<std::size_t>(cy) * grid.width + static_cast<std::size_t>(cx)] > 0;
      };
      while (x != end_x || y != end_y) {
        if (x < 0 || y < 0 || x >= grid.width || y >= grid.height) break;
        auto& cell = grid.cells[static_cast<std::size_t>(y) * grid.width + static_cast<std::size_t>(x)];
        if (cell > 0) break;
        cell = 0;
        if (next_x < next_y) { x += sx; next_x += delta_x; }
        else if (next_y < next_x) { y += sy; next_y += delta_y; }
        else {
          // A corner contact must not tunnel between touching obstacles.
          if (occupied(x + sx, y) || occupied(x, y + sy)) break;
          x += sx; y += sy; next_x += delta_x; next_y += delta_y;
        }
      }
    }
  }
  return Result<OccupancyGrid2D>::success(std::move(grid));
}

}  // namespace zkyd

#ifdef ZKYD_ENABLE_PLUGINLIB_EXPORT
PLUGINLIB_EXPORT_CLASS(zkyd::HeightFilteredProjection,
                       zkyd::MapProjectionPlugin)
#endif
