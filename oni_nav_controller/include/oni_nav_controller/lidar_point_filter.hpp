#ifndef ONI_NAV_CONTROLLER__LIDAR_POINT_FILTER_HPP_
#define ONI_NAV_CONTROLLER__LIDAR_POINT_FILTER_HPP_

#include <array>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

namespace oni_nav_controller
{

struct LidarSelfFilter
{
  struct Prism
  {
    std::array<Eigen::Vector2d, 4> base;
    double height;

    bool contains(const Eigen::Vector3d & point) const;
  };

  struct Box
  {
    Eigen::Vector3d min;
    Eigen::Vector3d max;

    bool contains(const Eigen::Vector3d & point) const;
  };

  double radius{0.0};
  double min_z{0.0};
  double max_z{0.55};
  std::vector<Prism> prisms{};
  std::vector<Box> boxes{};

  bool valid() const;
  bool excludes(const Eigen::Vector3d & point_base) const;
  static std::vector<Prism> parse_prisms(const std::vector<double> & values);
  static std::vector<Box> parse_boxes(const std::vector<double> & values);

  static std::optional<Eigen::Vector3d> transform_return(
    const Eigen::Vector3d & point_source, const Eigen::Isometry3d & source_to_base);

  std::optional<Eigen::Vector3d> point_in_base(
    const Eigen::Vector3d & point_source, const Eigen::Isometry3d & source_to_base) const;
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__LIDAR_POINT_FILTER_HPP_
