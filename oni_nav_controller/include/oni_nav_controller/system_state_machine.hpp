#ifndef ONI_NAV_CONTROLLER__SYSTEM_STATE_MACHINE_HPP_
#define ONI_NAV_CONTROLLER__SYSTEM_STATE_MACHINE_HPP_

#include <cstdint>

namespace oni_nav_controller
{

// Numeric values match oni_msgs/msg/SystemState. The core library does not
// depend on the message package.
struct SystemStateValue
{
  static constexpr uint8_t IDLE = 0;
  static constexpr uint8_t CHASE = 1;
  static constexpr uint8_t LOST = 2;
  static constexpr uint8_t STOP = 3;
};

// Selects /system/state when no external state node is running.
//
// IDLE  — no enrolled target yet (tracker idle / enrolling, bbox height 0)
// CHASE — tracker is following someone (lost == false, h > 0)
// LOST  — that target stayed lost for the failsafe timeout; search
// STOP  — BBox messages stopped while CHASE or LOST (detector failure)
class SystemStateMachine
{
public:
  struct Input
  {
    // A BBox arrived within bbox_timeout_ms.
    bool bbox_fresh{false};
    // Fresh BBox with lost == false and h > 0 (person tracker TRACKING).
    bool tracking{false};
    // Fresh BBox with h <= 0 (person tracker IDLE / ENROLLING: no last box).
    bool tracker_idle{false};
    // Failsafe lost timeout has elapsed (target_lost_timeout_ms).
    bool fully_lost{false};
  };

  uint8_t update(const Input & input);
  uint8_t state() const;
  static const char * name(uint8_t state);

private:
  uint8_t state_{SystemStateValue::IDLE};
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__SYSTEM_STATE_MACHINE_HPP_
