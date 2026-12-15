#include "oni_nav_controller/system_state_machine.hpp"

namespace oni_nav_controller
{

uint8_t SystemStateMachine::update(const Input & input)
{
  switch (state_) {
    case SystemStateValue::IDLE:
      if (input.tracking) {
        state_ = SystemStateValue::CHASE;
      }
      break;

    case SystemStateValue::CHASE:
      if (!input.bbox_fresh) {
        state_ = SystemStateValue::STOP;
      } else if (input.tracking) {
        state_ = SystemStateValue::CHASE;
      } else if (input.tracker_idle) {
        state_ = SystemStateValue::IDLE;
      } else if (input.fully_lost) {
        state_ = SystemStateValue::LOST;
      }
      break;

    case SystemStateValue::LOST:
      if (!input.bbox_fresh) {
        state_ = SystemStateValue::STOP;
      } else if (input.tracking) {
        state_ = SystemStateValue::CHASE;
      } else if (input.tracker_idle) {
        state_ = SystemStateValue::IDLE;
      }
      break;

    case SystemStateValue::STOP:
      if (!input.bbox_fresh) {
        break;
      }
      if (input.tracking) {
        state_ = SystemStateValue::CHASE;
      } else if (input.tracker_idle) {
        state_ = SystemStateValue::IDLE;
      } else {
        // Detector is back and the last target is still missing.
        state_ = SystemStateValue::LOST;
      }
      break;

    default:
      state_ = SystemStateValue::IDLE;
      break;
  }

  return state_;
}

uint8_t SystemStateMachine::state() const
{
  return state_;
}

const char * SystemStateMachine::name(uint8_t state)
{
  switch (state) {
    case SystemStateValue::IDLE:
      return "IDLE";
    case SystemStateValue::CHASE:
      return "CHASE";
    case SystemStateValue::LOST:
      return "LOST";
    case SystemStateValue::STOP:
      return "STOP";
    default:
      return "UNKNOWN";
  }
}

}  // namespace oni_nav_controller
