#ifndef ONI_NAV_CONTROLLER__VELOCITY_GUARD_HPP_
#define ONI_NAV_CONTROLLER__VELOCITY_GUARD_HPP_

#include <Eigen/Core>

#include <vector>

#include "oni_nav_controller/types.hpp"

namespace oni_nav_controller
{

// Last limit on the command, after NMPC and the motion controller.
//
// NMPC keeps obstacles only as soft costs, ignores points around the target and
// can follow a wrong target estimate, so it can still drive into a wall or the
// tracked person (both happened on the real robot on 2026-12-20). This guard
// uses every LiDAR point after the self-filter, the target included, and only
// removes velocity toward nearby points; motion along or away from them stays.
//
//   - Slow mode: an obstacle within slow_radius caps the translation speed to
//     slow_speed and the yaw rate to slow_omega. It stays on for slow_hold_s
//     after the last such obstacle.
//   - Approach limit: the velocity component toward an obstacle at distance d
//     is at most the speed that can still stop at stop_radius after latency_s
//     with brake_decel. It is 0 inside stop_radius.
//
// Points are grouped into 10-degree sectors around the robot, and the
// min_points - 1 nearest points of each sector are dropped as possible noise,
// so a single stray return does not slow the robot. All other points count.
class VelocityGuard
{
public:
  struct Status
  {
    bool slow{false};             // slow mode is on this cycle
    bool limited{false};          // the command changed by more than 1 mm/s (or mrad/s)
    bool obstacle{false};         // nearest_distance / nearest_bearing are valid
    double nearest_distance{0.0};  // [m] from the base_frame origin
    double nearest_bearing{0.0};  // [rad] 0 = forward, positive = left
  };

  explicit VelocityGuard(const VelocityGuardParams & params = VelocityGuardParams{});

  // points are in base_frame. dt is the time since the previous call.
  Velocity3 apply(
    const Velocity3 & cmd, const std::vector<Eigen::Vector3d> & points, double dt);

  // Largest speed toward a point at this distance that can still stop at stop_radius.
  double allowed_approach_speed(double distance) const;

  const Status & status() const;
  const VelocityGuardParams & params() const;

private:
  VelocityGuardParams params_;
  double slow_remaining_s_{0.0};
  Status status_;
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__VELOCITY_GUARD_HPP_
