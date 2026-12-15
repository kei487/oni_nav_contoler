#ifndef ONI_NAV_CONTROLLER__OBSTACLE_MODEL_HPP_
#define ONI_NAV_CONTROLLER__OBSTACLE_MODEL_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Dense>

#include "oni_nav_controller/types.hpp"

namespace oni_nav_controller
{

class ObstacleModel
{
public:
  explicit ObstacleModel(const NmpcParams & params = NmpcParams{});

  // LiDAR points (base_link) inside the height band, outside the footprint
  // self-filter (obstacle_min_range), within max range, away from the target,
  // thinned to one point per grid cell.
  std::vector<Eigen::Vector2d> build_obstacle_set(
    const std::vector<Eigen::Vector3d> & lidar_points_base,
    const Target2D & target) const;

  // Up to max_count obstacles closest to the path, kept apart so that a single
  // wall cannot take every slot.
  std::vector<Eigen::Vector2d> select_near_path(
    const std::vector<Eigen::Vector2d> & obstacles,
    const std::vector<Eigen::Vector2d> & path,
    std::size_t max_count) const;

  double min_distance(double px, double py, const std::vector<Eigen::Vector2d> & obstacles) const;

private:
  NmpcParams params_;
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__OBSTACLE_MODEL_HPP_
