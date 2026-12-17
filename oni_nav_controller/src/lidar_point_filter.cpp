#include "oni_nav_controller/lidar_point_filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace oni_nav_controller
{
namespace
{
double cross(const Eigen::Vector2d & a, const Eigen::Vector2d & b, const Eigen::Vector2d & p)
{
  return (b.x() - a.x()) * (p.y() - a.y()) - (b.y() - a.y()) * (p.x() - a.x());
}

bool on_segment(
  const Eigen::Vector2d & a, const Eigen::Vector2d & b, const Eigen::Vector2d & p, double side)
{
  return side == 0.0 && (p.array() >= a.cwiseMin(b).array()).all() &&
         (p.array() <= a.cwiseMax(b).array()).all();
}

bool opposite_signs(double a, double b)
{
  return (a < 0.0 && b > 0.0) || (a > 0.0 && b < 0.0);
}

bool intersects(
  const Eigen::Vector2d & a, const Eigen::Vector2d & b,
  const Eigen::Vector2d & c, const Eigen::Vector2d & d)
{
  const double abc = cross(a, b, c);
  const double abd = cross(a, b, d);
  const double cda = cross(c, d, a);
  const double cdb = cross(c, d, b);
  return (opposite_signs(abc, abd) && opposite_signs(cda, cdb)) ||
         on_segment(a, b, c, abc) || on_segment(a, b, d, abd) ||
         on_segment(c, d, a, cda) || on_segment(c, d, b, cdb);
}

bool valid_base(const std::array<Eigen::Vector2d, 4> & base)
{
  for (size_t i = 0; i < base.size(); ++i) {
    if (cross(base[i], base[(i + 1) % 4], base[(i + 2) % 4]) == 0.0) {
      return false;
    }
  }
  return !intersects(base[0], base[1], base[2], base[3]) &&
         !intersects(base[1], base[2], base[3], base[0]);
}

bool finite_values(const std::vector<double> & values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {
    return std::isfinite(value);
  });
}
}  // namespace

bool LidarSelfFilter::Prism::contains(const Eigen::Vector3d & point) const
{
  if (point.z() < 0.0 || point.z() > height) {
    return false;
  }

  const Eigen::Vector2d xy = point.head<2>();
  bool inside = false;
  for (size_t i = 0; i < base.size(); ++i) {
    const auto & a = base[i];
    const auto & b = base[(i + 1) % base.size()];
    const double side = cross(a, b, xy);
    if (on_segment(a, b, xy, side)) {
      return true;
    }
    // Toggle for each edge that crosses the horizontal ray to the right of the point.
    if ((a.y() > xy.y()) != (b.y() > xy.y()) && (side > 0.0) == (b.y() > a.y())) {
      inside = !inside;
    }
  }
  return inside;
}

bool LidarSelfFilter::Box::contains(const Eigen::Vector3d & point) const
{
  return (point.array() >= min.array()).all() && (point.array() <= max.array()).all();
}

bool LidarSelfFilter::valid() const
{
  return std::isfinite(radius) && radius >= 0.0 &&
         std::isfinite(min_z) && std::isfinite(max_z) && min_z <= max_z;
}

bool LidarSelfFilter::excludes(const Eigen::Vector3d & point) const
{
  if (radius > 0.0 && point.z() >= min_z && point.z() <= max_z &&
    point.head<2>().squaredNorm() <= radius * radius)
  {
    return true;
  }
  return std::any_of(boxes.begin(), boxes.end(), [&point](const auto & box) {
    return box.contains(point);
  }) || std::any_of(prisms.begin(), prisms.end(), [&point](const auto & prism) {
    return prism.contains(point);
  });
}

std::vector<LidarSelfFilter::Prism> LidarSelfFilter::parse_prisms(
  const std::vector<double> & values)
{
  constexpr size_t stride = 9;
  if (values.size() % stride != 0 || !finite_values(values)) {
    throw std::invalid_argument("lidar_self_filter_prisms requires groups of 9 finite numbers");
  }
  std::vector<Prism> prisms;
  for (size_t i = 0; i < values.size(); i += stride) {
    Prism prism{{
      Eigen::Vector2d(values[i], values[i + 1]),
      Eigen::Vector2d(values[i + 2], values[i + 3]),
      Eigen::Vector2d(values[i + 4], values[i + 5]),
      Eigen::Vector2d(values[i + 6], values[i + 7])}, values[i + 8]};
    if (prism.height <= 0.0 || !valid_base(prism.base)) {
      throw std::invalid_argument(
        "lidar_self_filter_prisms requires four perimeter-ordered corners of a simple "
        "quadrilateral and a positive height");
    }
    prisms.push_back(prism);
  }
  return prisms;
}

std::vector<LidarSelfFilter::Box> LidarSelfFilter::parse_boxes(
  const std::vector<double> & values)
{
  constexpr size_t stride = 6;
  if (values.size() % stride != 0 || !finite_values(values)) {
    throw std::invalid_argument("lidar_self_filter_boxes requires groups of 6 finite numbers");
  }
  std::vector<Box> boxes;
  for (size_t i = 0; i < values.size(); i += stride) {
    const Eigen::Vector3d a(values[i], values[i + 1], values[i + 2]);
    const Eigen::Vector3d b(values[i + 3], values[i + 4], values[i + 5]);
    if ((a.array() == b.array()).any()) {
      throw std::invalid_argument("lidar_self_filter_boxes requires nonzero size on all axes");
    }
    boxes.push_back({a.cwiseMin(b), a.cwiseMax(b)});
  }
  return boxes;
}

std::optional<Eigen::Vector3d> LidarSelfFilter::transform_return(
  const Eigen::Vector3d & point_source, const Eigen::Isometry3d & source_to_base)
{
  // Livox encodes a no-return as zero in sensor coordinates.
  if (!point_source.allFinite() || point_source.isZero(0.0)) {
    return std::nullopt;
  }
  return source_to_base * point_source;
}

std::optional<Eigen::Vector3d> LidarSelfFilter::point_in_base(
  const Eigen::Vector3d & point_source, const Eigen::Isometry3d & source_to_base) const
{
  const auto point = transform_return(point_source, source_to_base);
  return point && !excludes(*point) ? point : std::nullopt;
}
}  // namespace oni_nav_controller
