#include "oni_nav_controller/motion_controller.hpp"

#include <algorithm>
#include <cmath>

namespace oni_nav_controller
{

namespace
{
constexpr uint8_t kSystemIdle = 0;
constexpr uint8_t kSystemChase = 1;
constexpr uint8_t kSystemLost = 2;
constexpr uint8_t kSystemStop = 3;
}  // namespace

MotionController::MotionController(const MotionControllerParams & params)
: params_(params)
{
}

Velocity3 MotionController::compute(
  const std::optional<Velocity3> & desired,
  uint8_t system_state,
  bool emergency_stop,
  double dt)
{
  const double max_delta = std::max(params_.decel_rate * dt, 1e-6);

  if (system_state == kSystemStop) {
    status_ = NavStatus::STOPPED;
    decelerate(max_delta);
    return last_cmd_;
  }

  if (system_state == kSystemIdle) {
    status_ = NavStatus::IDLE;
    last_cmd_ = {0.0, 0.0, 0.0};
    return last_cmd_;
  }

  // Detector failure takes precedence over the LOST search pattern.
  if (emergency_stop) {
    status_ = NavStatus::DECEL;
    decelerate(max_delta);
    return last_cmd_;
  }

  if (system_state == kSystemLost) {
    return search(max_delta, dt);
  }

  if (system_state == kSystemChase) {
    if (!desired) {
      status_ = NavStatus::DECEL;
      decelerate(max_delta);
      return last_cmd_;
    }
    status_ = NavStatus::CHASE;
    last_cmd_ = *desired;
    return last_cmd_;
  }

  status_ = NavStatus::IDLE;
  last_cmd_ = {0.0, 0.0, 0.0};
  return last_cmd_;
}

Velocity3 MotionController::search(double max_delta, double dt)
{
  if (status_ != NavStatus::REACQUIRE) {
    search_phase_ = SearchPhase::BRAKING;
    search_phase_elapsed_ = 0.0;
  }
  status_ = NavStatus::REACQUIRE;

  if (search_phase_ == SearchPhase::BRAKING) {
    decelerate(max_delta);
    if (last_cmd_.vx != 0.0 || last_cmd_.vy != 0.0) {
      return last_cmd_;
    }
    search_phase_ = SearchPhase::TURNING;
  } else {
    // dt measures how long the previous command has been active.
    search_phase_elapsed_ += dt;
    const double duration = search_phase_ == SearchPhase::TURNING ?
      params_.reacquire_spin_duration_s : params_.reacquire_pause_duration_s;
    if (search_phase_elapsed_ >= duration) {
      search_phase_ = search_phase_ == SearchPhase::TURNING ?
        SearchPhase::PAUSING : SearchPhase::TURNING;
      search_phase_elapsed_ = 0.0;
    }
  }

  last_cmd_.omega = search_phase_ == SearchPhase::TURNING ? params_.reacquire_spin_rate : 0.0;
  return last_cmd_;
}

NavStatus MotionController::status() const
{
  return status_;
}

const Velocity3 & MotionController::last_command() const
{
  return last_cmd_;
}

void MotionController::set_last_command(const Velocity3 & sent)
{
  last_cmd_ = sent;
}

double MotionController::approach_zero(double value, double max_delta)
{
  if (std::abs(value) <= max_delta) {
    return 0.0;
  }
  return value - std::copysign(max_delta, value);
}

void MotionController::decelerate(double max_delta)
{
  last_cmd_.vx = approach_zero(last_cmd_.vx, max_delta);
  last_cmd_.vy = approach_zero(last_cmd_.vy, max_delta);
  last_cmd_.omega = approach_zero(last_cmd_.omega, max_delta);
}

}  // namespace oni_nav_controller
