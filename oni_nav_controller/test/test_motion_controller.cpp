#include <cmath>
#include <optional>

#include "gtest/gtest.h"
#include "oni_nav_controller/motion_controller.hpp"

using oni_nav_controller::MotionController;
using oni_nav_controller::MotionControllerParams;
using oni_nav_controller::NavStatus;
using oni_nav_controller::Velocity3;

TEST(MotionControllerTest, IdleStateZerosVelocity)
{
  MotionController controller;
  const auto cmd = controller.compute(Velocity3{1.0, 0.0, 0.5}, 0, false, 0.05);
  EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
  EXPECT_EQ(controller.status(), NavStatus::IDLE);
}

TEST(MotionControllerTest, ChaseStateUsesDesiredVelocity)
{
  MotionController controller;
  Velocity3 desired;
  desired.vx = 0.8;
  desired.vy = 0.1;
  desired.omega = 0.2;
  const auto cmd = controller.compute(desired, 1, false, 0.05);
  EXPECT_DOUBLE_EQ(cmd.vx, 0.8);
  EXPECT_DOUBLE_EQ(cmd.vy, 0.1);
  EXPECT_DOUBLE_EQ(cmd.omega, 0.2);
  EXPECT_EQ(controller.status(), NavStatus::CHASE);
}

TEST(MotionControllerTest, EmergencyStopDecelerates)
{
  MotionControllerParams params;
  params.decel_rate = 2.0;
  MotionController controller(params);

  controller.compute(Velocity3{1.0, 0.0, 0.0}, 1, false, 0.05);
  const auto cmd = controller.compute(Velocity3{1.0, 0.0, 0.0}, 1, true, 0.05);
  EXPECT_LT(std::abs(cmd.vx), 1.0);
  EXPECT_EQ(controller.status(), NavStatus::DECEL);
}

TEST(MotionControllerTest, LostStateAlternatesTurningAndStationaryPauses)
{
  MotionControllerParams params;
  params.reacquire_spin_rate = 0.5;
  params.reacquire_spin_duration_s = 0.5;
  params.reacquire_pause_duration_s = 0.75;
  MotionController controller(params);

  for (const double expected_omega : {0.5, 0.5, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0}) {
    const auto cmd = controller.compute(std::nullopt, 2, false, 0.25);
    EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(cmd.vy, 0.0);
    EXPECT_DOUBLE_EQ(cmd.omega, expected_omega);
    EXPECT_EQ(controller.status(), NavStatus::REACQUIRE);
  }
}

TEST(MotionControllerTest, LostStateBrakesBeforeTurningInPlace)
{
  MotionControllerParams params;
  params.decel_rate = 2.0;
  MotionController controller(params);

  controller.compute(Velocity3{0.75, -0.5, 0.0}, 1, false, 0.25);
  const auto braking = controller.compute(std::nullopt, 2, false, 0.25);
  EXPECT_DOUBLE_EQ(braking.vx, 0.25);
  EXPECT_DOUBLE_EQ(braking.vy, 0.0);
  EXPECT_DOUBLE_EQ(braking.omega, 0.0);

  const auto turning = controller.compute(std::nullopt, 2, false, 0.25);
  EXPECT_DOUBLE_EQ(turning.vx, 0.0);
  EXPECT_DOUBLE_EQ(turning.vy, 0.0);
  EXPECT_DOUBLE_EQ(turning.omega, params.reacquire_spin_rate);
}

TEST(MotionControllerTest, ReacquisitionInterruptsPauseAndNextSearchStartsWithTurn)
{
  MotionControllerParams params;
  params.reacquire_spin_duration_s = 0.25;
  MotionController controller(params);

  controller.compute(std::nullopt, 2, false, 0.25);
  const auto paused = controller.compute(std::nullopt, 2, false, 0.25);
  ASSERT_DOUBLE_EQ(paused.omega, 0.0);

  const auto chase = controller.compute(Velocity3{0.25, 0.0, -0.5}, 1, false, 0.25);
  EXPECT_EQ(controller.status(), NavStatus::CHASE);
  EXPECT_DOUBLE_EQ(chase.vx, 0.25);
  EXPECT_DOUBLE_EQ(chase.omega, -0.5);

  const auto turning = controller.compute(std::nullopt, 2, false, 0.25);
  EXPECT_DOUBLE_EQ(turning.omega, params.reacquire_spin_rate);
}

TEST(MotionControllerTest, EmergencyStopOverridesLostSearch)
{
  MotionControllerParams params;
  params.decel_rate = 2.0;
  params.reacquire_spin_rate = 0.8;
  MotionController controller(params);

  controller.compute(std::nullopt, 2, false, 0.05);
  const auto cmd = controller.compute(std::nullopt, 2, true, 0.05);
  EXPECT_NEAR(cmd.omega, 0.7, 1e-9);
  EXPECT_EQ(controller.status(), NavStatus::DECEL);
}

TEST(MotionControllerTest, ChaseWithoutCommandDeceleratesToStop)
{
  MotionControllerParams params;
  params.decel_rate = 2.0;
  MotionController controller(params);

  controller.compute(Velocity3{1.0, -0.4, 0.5}, 1, false, 0.05);
  const auto first = controller.compute(std::nullopt, 1, false, 0.05);
  EXPECT_NEAR(first.vx, 0.9, 1e-9);
  EXPECT_NEAR(first.vy, -0.3, 1e-9);
  EXPECT_NEAR(first.omega, 0.4, 1e-9);
  EXPECT_EQ(controller.status(), NavStatus::DECEL);

  Velocity3 cmd = first;
  for (int i = 0; i < 9; ++i) {
    cmd = controller.compute(std::nullopt, 1, false, 0.05);
  }
  EXPECT_NEAR(cmd.vx, 0.0, 1e-9);
  EXPECT_NEAR(cmd.vy, 0.0, 1e-9);
  EXPECT_NEAR(cmd.omega, 0.0, 1e-9);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
