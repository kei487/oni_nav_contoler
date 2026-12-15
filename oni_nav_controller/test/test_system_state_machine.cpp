#include "gtest/gtest.h"
#include "oni_nav_controller/system_state_machine.hpp"

using oni_nav_controller::SystemStateMachine;
using oni_nav_controller::SystemStateValue;

namespace
{

SystemStateMachine::Input tracking_input()
{
  SystemStateMachine::Input input;
  input.bbox_fresh = true;
  input.tracking = true;
  return input;
}

SystemStateMachine::Input enrolling_input()
{
  SystemStateMachine::Input input;
  input.bbox_fresh = true;
  input.tracker_idle = true;
  return input;
}

SystemStateMachine::Input brief_loss_input()
{
  SystemStateMachine::Input input;
  input.bbox_fresh = true;
  return input;
}

SystemStateMachine::Input full_loss_input()
{
  SystemStateMachine::Input input;
  input.bbox_fresh = true;
  input.fully_lost = true;
  return input;
}

SystemStateMachine::Input detector_down_input()
{
  return SystemStateMachine::Input{};
}

}  // namespace

TEST(SystemStateMachineTest, StartsIdleAndWaitsForEnrollment)
{
  SystemStateMachine machine;
  EXPECT_EQ(machine.state(), SystemStateValue::IDLE);

  EXPECT_EQ(machine.update(enrolling_input()), SystemStateValue::IDLE);
  EXPECT_EQ(machine.update(detector_down_input()), SystemStateValue::IDLE);
  EXPECT_EQ(machine.update(full_loss_input()), SystemStateValue::IDLE);
}

TEST(SystemStateMachineTest, TrackingStartsChase)
{
  SystemStateMachine machine;
  EXPECT_EQ(machine.update(tracking_input()), SystemStateValue::CHASE);
  EXPECT_EQ(machine.update(tracking_input()), SystemStateValue::CHASE);
}

TEST(SystemStateMachineTest, BriefLossStaysInChaseUntilTimeout)
{
  SystemStateMachine machine;
  machine.update(tracking_input());

  EXPECT_EQ(machine.update(brief_loss_input()), SystemStateValue::CHASE);
}

TEST(SystemStateMachineTest, FullLossSearchesThenReacquires)
{
  SystemStateMachine machine;
  machine.update(tracking_input());

  EXPECT_EQ(machine.update(full_loss_input()), SystemStateValue::LOST);
  EXPECT_EQ(machine.update(full_loss_input()), SystemStateValue::LOST);
  EXPECT_EQ(machine.update(tracking_input()), SystemStateValue::CHASE);
}

TEST(SystemStateMachineTest, ClearedTrackerReturnsToIdle)
{
  SystemStateMachine machine;
  machine.update(tracking_input());
  machine.update(full_loss_input());
  EXPECT_EQ(machine.state(), SystemStateValue::LOST);

  EXPECT_EQ(machine.update(enrolling_input()), SystemStateValue::IDLE);
  EXPECT_EQ(machine.update(tracking_input()), SystemStateValue::CHASE);
  EXPECT_EQ(machine.update(enrolling_input()), SystemStateValue::IDLE);
}

TEST(SystemStateMachineTest, DetectorLossStopsAndResumes)
{
  SystemStateMachine machine;
  machine.update(tracking_input());

  EXPECT_EQ(machine.update(detector_down_input()), SystemStateValue::STOP);
  EXPECT_EQ(machine.update(detector_down_input()), SystemStateValue::STOP);
  EXPECT_EQ(machine.update(tracking_input()), SystemStateValue::CHASE);

  machine.update(full_loss_input());
  EXPECT_EQ(machine.update(detector_down_input()), SystemStateValue::STOP);
  EXPECT_EQ(machine.update(full_loss_input()), SystemStateValue::LOST);
  EXPECT_EQ(machine.update(enrolling_input()), SystemStateValue::IDLE);
}
