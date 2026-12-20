#include "oni_nav_controller/velocity_guard.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace oni_nav_controller
{

namespace
{
constexpr int kSectorCount = 36;    // 10 degrees each
// Farther points never limit the speed: allowed_approach_speed(2.0) is about
// 1.8 m/s with the defaults, above any v_max in use.
constexpr double kMaxRange = 2.0;
constexpr int kMaxProjections = 10;
constexpr double kTolerance = 1e-6;
constexpr double kReportThreshold = 1e-3;  // smaller changes do not count as limited
constexpr double kPi = 3.14159265358979323846;

struct NearPoint
{
  Eigen::Vector2d position;
  double distance;
  int sector;
};
}  // namespace

VelocityGuard::VelocityGuard(const VelocityGuardParams & params)
: params_(params)
{
}

double VelocityGuard::allowed_approach_speed(double distance) const
{
  const double gap = distance - params_.stop_radius;
  if (gap <= 0.0) {
    return 0.0;
  }
  // Distance covered during the delay plus the braking distance equals the gap:
  //   v * t + v^2 / (2 a) = gap
  const double a = std::max(params_.brake_decel, 1e-3);
  const double t = std::max(params_.latency_s, 0.0);
  return a * (-t + std::sqrt(t * t + 2.0 * gap / a));
}

Velocity3 VelocityGuard::apply(
  const Velocity3 & cmd, const std::vector<Eigen::Vector3d> & points, double dt)
{
  status_ = Status{};
  if (!params_.enabled) {
    return cmd;
  }

  // Drop the min_points - 1 nearest points of each sector as possible noise;
  // every other point is an obstacle.
  std::vector<NearPoint> near;
  for (const auto & p : points) {
    if (p.z() < params_.min_height || p.z() > params_.max_height) {
      continue;
    }
    const double distance = std::hypot(p.x(), p.y());
    if (distance < params_.min_range || distance > kMaxRange) {
      continue;
    }
    const double bearing = std::atan2(p.y(), p.x());
    const int sector = std::clamp(
      static_cast<int>(std::floor((bearing + kPi) / (2.0 * kPi) * kSectorCount)),
      0, kSectorCount - 1);
    near.push_back({Eigen::Vector2d(p.x(), p.y()), distance, sector});
  }
  std::sort(
    near.begin(), near.end(),
    [](const NearPoint & a, const NearPoint & b) {return a.distance < b.distance;});

  const int needed = std::max(params_.min_points, 1);
  std::array<int, kSectorCount> counts{};
  std::vector<NearPoint> obstacles;  // nearest first
  for (const auto & point : near) {
    if (++counts[point.sector] >= needed) {
      obstacles.push_back(point);
    }
  }

  if (!obstacles.empty()) {
    status_.obstacle = true;
    status_.nearest_distance = obstacles.front().distance;
    status_.nearest_bearing =
      std::atan2(obstacles.front().position.y(), obstacles.front().position.x());
  }

  if (status_.obstacle && status_.nearest_distance < params_.slow_radius) {
    slow_remaining_s_ = params_.slow_hold_s;
    status_.slow = true;
  } else if (slow_remaining_s_ > 0.0) {
    slow_remaining_s_ -= std::max(dt, 0.0);
    status_.slow = slow_remaining_s_ > 1e-9;
  }

  Eigen::Vector2d velocity(cmd.vx, cmd.vy);
  double omega = cmd.omega;
  if (status_.slow) {
    const double speed = velocity.norm();
    if (speed > params_.slow_speed) {
      velocity *= params_.slow_speed / speed;
    }
    omega = std::clamp(omega, -params_.slow_omega, params_.slow_omega);
  }

  // Remove the excess velocity toward each obstacle. Each step only shortens
  // the velocity (the removed part points at the obstacle), so the slow-mode cap
  // still holds, and an obstacle whose limit is above the speed never binds.
  const double max_speed = velocity.norm();
  std::vector<Eigen::Vector2d> directions;
  std::vector<double> limits;
  for (const auto & obstacle : obstacles) {
    const double limit = allowed_approach_speed(obstacle.distance);
    if (limit >= max_speed) {
      break;  // obstacles are sorted by distance and the limit grows with it
    }
    directions.push_back(obstacle.position / obstacle.distance);
    limits.push_back(limit);
  }
  const auto worst_excess = [&](const Eigen::Vector2d & v, size_t & index) {
      double worst = 0.0;
      for (size_t i = 0; i < directions.size(); ++i) {
        const double excess = directions[i].dot(v) - limits[i];
        if (excess > worst) {
          worst = excess;
          index = i;
        }
      }
      return worst;
    };
  for (int step = 0; step < kMaxProjections; ++step) {
    size_t index = 0;
    const double excess = worst_excess(velocity, index);
    if (excess <= kTolerance) {
      break;
    }
    velocity -= excess * directions[index];
  }
  size_t unused = 0;
  if (worst_excess(velocity, unused) > 1e-3) {
    // Obstacles on several sides (a narrow gap): stop translating.
    velocity.setZero();
  }

  const Velocity3 out{velocity.x(), velocity.y(), omega};
  status_.limited =
    std::abs(out.vx - cmd.vx) > kReportThreshold ||
    std::abs(out.vy - cmd.vy) > kReportThreshold ||
    std::abs(out.omega - cmd.omega) > kReportThreshold;
  return out;
}

const VelocityGuard::Status & VelocityGuard::status() const
{
  return status_;
}

const VelocityGuardParams & VelocityGuard::params() const
{
  return params_;
}

}  // namespace oni_nav_controller
