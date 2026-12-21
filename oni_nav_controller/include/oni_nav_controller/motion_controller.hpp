#ifndef ONI_NAV_CONTROLLER__MOTION_CONTROLLER_HPP_
#define ONI_NAV_CONTROLLER__MOTION_CONTROLLER_HPP_

#include <cstdint>
#include <optional>

#include "oni_nav_controller/types.hpp"

namespace oni_nav_controller
{

class MotionController
{
public:
  explicit MotionController(const MotionControllerParams & params = MotionControllerParams{});

  // desired is empty when there is no command this cycle (target briefly lost,
  // solver failure); CHASE then decelerates instead of stopping dead.
  // emergency_stop decelerates to a stop in CHASE and LOST.
  // Search uses fresh odometry yaw when available, or integrates the sent command.
  Velocity3 compute(
    const std::optional<Velocity3> & desired,
    uint8_t system_state,
    bool emergency_stop,
    double dt,
    bool target_was_on_right = false,
    std::optional<double> yaw = std::nullopt);

  NavStatus status() const;
  const Velocity3 & last_command() const;

  // The command actually sent after a later limit (VelocityGuard). Deceleration
  // and the search braking then start from it, not from the unlimited command.
  void set_last_command(const Velocity3 & sent);

private:
  enum class SearchPhase {BRAKING, TURNING, PAUSING};

  static double approach_zero(double value, double max_delta);
  void decelerate(double max_delta);
  Velocity3 search(
    double max_delta, double dt, bool target_was_on_right, std::optional<double> yaw);

  MotionControllerParams params_;
  Velocity3 last_cmd_;
  NavStatus status_{NavStatus::IDLE};
  SearchPhase search_phase_{SearchPhase::BRAKING};
  double search_direction_{1.0};
  double search_angle_rad_{0.0};
  double pause_elapsed_s_{0.0};
  std::optional<double> previous_search_yaw_;
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__MOTION_CONTROLLER_HPP_
