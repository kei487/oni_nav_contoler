#include "oni_nav_controller/obstacle_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <utility>

namespace oni_nav_controller
{

namespace
{
constexpr double kGridSize = 0.1;
constexpr double kMaxSpacing = 0.2;
}  // namespace

ObstacleModel::ObstacleModel(const NmpcParams & params)
: params_(params)
{
}

std::vector<Eigen::Vector2d> ObstacleModel::build_obstacle_set(
  const std::vector<Eigen::Vector3d> & lidar_points_base,
  const Target2D & target) const
{
  std::vector<Eigen::Vector2d> obstacles;
  std::unordered_set<uint64_t> occupied_cells;

  // obstacle_min_range is the circular footprint self-filter: drop returns on
  // the robot body, but keep near-field obstacle points just outside it.
  for (const auto & point : lidar_points_base) {
    if (point.z() < params_.obstacle_min_height || point.z() > params_.obstacle_max_height) {
      continue;
    }
    const double range = std::hypot(point.x(), point.y());
    if (range < params_.obstacle_min_range || range > params_.obstacle_max_range) {
      continue;
    }
    if (target.valid) {
      const double dx = point.x() - target.x;
      const double dy = point.y() - target.y;
      if (std::hypot(dx, dy) < params_.target_exclude_radius) {
        continue;
      }
    }

    const auto cell_x = static_cast<int32_t>(std::floor(point.x() / kGridSize));
    const auto cell_y = static_cast<int32_t>(std::floor(point.y() / kGridSize));
    const uint64_t cell =
      (static_cast<uint64_t>(static_cast<uint32_t>(cell_x)) << 32) |
      static_cast<uint32_t>(cell_y);
    if (!occupied_cells.insert(cell).second) {
      continue;
    }
    obstacles.emplace_back(point.x(), point.y());
  }

  return obstacles;
}

std::vector<Eigen::Vector2d> ObstacleModel::select_near_path(
  const std::vector<Eigen::Vector2d> & obstacles,
  const std::vector<Eigen::Vector2d> & path,
  std::size_t max_count) const
{
  const std::vector<Eigen::Vector2d> origin_only{Eigen::Vector2d::Zero()};
  const auto & reference = path.empty() ? origin_only : path;

  std::vector<std::pair<double, std::size_t>> by_clearance;
  by_clearance.reserve(obstacles.size());
  for (std::size_t i = 0; i < obstacles.size(); ++i) {
    double clearance_sq = std::numeric_limits<double>::infinity();
    for (const auto & point : reference) {
      clearance_sq = std::min(clearance_sq, (obstacles[i] - point).squaredNorm());
    }
    by_clearance.emplace_back(clearance_sq, i);
  }
  std::sort(by_clearance.begin(), by_clearance.end());

  // Spacing must stay below 2 * d_safe, or the robot could slip between two
  // selected points of the same wall.
  const double min_spacing = std::min(kMaxSpacing, params_.d_safe);
  const double min_spacing_sq = min_spacing * min_spacing;
  std::vector<Eigen::Vector2d> selected;
  for (const auto & entry : by_clearance) {
    if (selected.size() >= max_count) {
      break;
    }
    const auto & candidate = obstacles[entry.second];
    const bool crowded = std::any_of(
      selected.begin(), selected.end(),
      [&](const Eigen::Vector2d & kept) {
        return (kept - candidate).squaredNorm() < min_spacing_sq;
      });
    if (!crowded) {
      selected.push_back(candidate);
    }
  }
  return selected;
}

double ObstacleModel::min_distance(
  double px, double py,
  const std::vector<Eigen::Vector2d> & obstacles) const
{
  if (obstacles.empty()) {
    return std::numeric_limits<double>::infinity();
  }

  double min_dist = std::numeric_limits<double>::infinity();
  for (const auto & obs : obstacles) {
    const double dist = std::hypot(px - obs.x(), py - obs.y());
    min_dist = std::min(min_dist, dist);
  }
  return min_dist;
}

}  // namespace oni_nav_controller
