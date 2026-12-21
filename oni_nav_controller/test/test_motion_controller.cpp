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

TEST(MotionControllerTest, LostStateTurnsSixtyDegreesThenPausesForOneAndAHalfSeconds)
{
  MotionControllerParams params;
  params.omega_max = 2.5;
  constexpr double dt = 0.05;

  for (const bool target_was_on_right : {false, true}) {
    SCOPED_TRACE(target_was_on_right);
    MotionController controller(params);
    const double direction = target_was_on_right ? -1.0 : 1.0;
    double yaw = direction * 3.0;
    auto step = [&] {
        return controller.compute(std::nullopt, 2, false, dt, target_was_on_right, yaw);
      };
    EXPECT_DOUBLE_EQ(step().omega, direction * params.omega_max);

    for (int turn = 0; turn < 2; ++turn) {
      // Odometry crosses +/-pi in the first turn. At 55 degrees, the robot
      // is still turning even though the nominal 60-degree time has passed.
      for (int i = 0; i < 11; ++i) {
        yaw = std::remainder(yaw + direction * 5.0 * M_PI / 180.0, 2.0 * M_PI);
        const auto cmd = step();
        EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
        EXPECT_DOUBLE_EQ(cmd.vy, 0.0);
        EXPECT_DOUBLE_EQ(cmd.omega, direction * params.omega_max);
        EXPECT_EQ(controller.status(), NavStatus::REACQUIRE);
      }
      yaw = std::remainder(yaw + direction * 5.0 * M_PI / 180.0, 2.0 * M_PI);
      EXPECT_DOUBLE_EQ(step().omega, 0.0);
      for (int i = 1; i < 30; ++i) {
        const auto paused = step();
        EXPECT_DOUBLE_EQ(paused.vx, 0.0);
        EXPECT_DOUBLE_EQ(paused.vy, 0.0);
        EXPECT_DOUBLE_EQ(paused.omega, 0.0);
      }
      EXPECT_DOUBLE_EQ(step().omega, direction * params.omega_max);
    }
  }
}

TEST(MotionControllerTest, LostStateWithoutOdometryCountsTheLimitedCommand)
{
  MotionController controller;
  constexpr double dt = 0.25;
  const auto first_turn = controller.compute(std::nullopt, 2, false, dt, true);
  EXPECT_DOUBLE_EQ(first_turn.omega, -MotionControllerParams{}.omega_max);

  for (int i = 0; i < 13; ++i) {
    controller.set_last_command({0.0, 0.0, -0.3});
    // Keep turning right even if the input direction changes during the search.
    const auto turning = controller.compute(std::nullopt, 2, false, dt, false);
    EXPECT_DOUBLE_EQ(turning.omega, first_turn.omega);
  }
  controller.set_last_command({0.0, 0.0, -0.3});
  EXPECT_DOUBLE_EQ(controller.compute(std::nullopt, 2, false, dt).omega, 0.0);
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
  EXPECT_DOUBLE_EQ(turning.omega, params.omega_max);
}

TEST(MotionControllerTest, ReacquisitionInterruptsPauseAndNextSearchStartsWithTurn)
{
  MotionControllerParams params;
  MotionController controller(params);

  controller.compute(std::nullopt, 2, false, 0.25, false, 0.0);
  const auto paused = controller.compute(std::nullopt, 2, false, 0.25, false, M_PI / 3.0);
  ASSERT_DOUBLE_EQ(paused.omega, 0.0);

  const auto chase = controller.compute(Velocity3{0.25, 0.0, -0.5}, 1, false, 0.25);
  EXPECT_EQ(controller.status(), NavStatus::CHASE);
  EXPECT_DOUBLE_EQ(chase.vx, 0.25);
  EXPECT_DOUBLE_EQ(chase.omega, -0.5);

  const auto turning = controller.compute(std::nullopt, 2, false, 0.25, true);
  EXPECT_DOUBLE_EQ(turning.omega, -params.omega_max);
}

TEST(MotionControllerTest, EmergencyStopOverridesLostSearch)
{
  MotionControllerParams params;
  params.decel_rate = 2.0;
  params.omega_max = 0.8;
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
