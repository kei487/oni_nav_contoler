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
  Velocity3 compute(
    const std::optional<Velocity3> & desired,
    uint8_t system_state,
    bool emergency_stop,
    double dt);

  NavStatus status() const;
  const Velocity3 & last_command() const;

private:
  static double approach_zero(double value, double max_delta);
  void decelerate(double max_delta);

  MotionControllerParams params_;
  Velocity3 last_cmd_;
  NavStatus status_{NavStatus::IDLE};
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__MOTION_CONTROLLER_HPP_
