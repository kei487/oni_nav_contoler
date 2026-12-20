#include <Eigen/Core>

#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "oni_nav_controller/motion_controller.hpp"
#include "oni_nav_controller/velocity_guard.hpp"

using oni_nav_controller::MotionController;
using oni_nav_controller::NavStatus;
using oni_nav_controller::Velocity3;
using oni_nav_controller::VelocityGuard;
using oni_nav_controller::VelocityGuardParams;

namespace
{
constexpr double kDt = 0.05;

// Points on a straight line segment at a body height, a few per centimetre.
std::vector<Eigen::Vector3d> line(
  double x1, double y1, double x2, double y2, double z = 0.4, int count = 200)
{
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < count; ++i) {
    const double s = static_cast<double>(i) / (count - 1);
    points.emplace_back(x1 + s * (x2 - x1), y1 + s * (y2 - y1), z);
  }
  return points;
}

double speed(const Velocity3 & v)
{
  return std::hypot(v.vx, v.vy);
}
}  // namespace

TEST(VelocityGuardTest, NoObstaclesKeepsCommand)
{
  VelocityGuard guard;
  const Velocity3 cmd{1.0, 0.2, 0.5};
  const auto out = guard.apply(cmd, {}, kDt);
  EXPECT_DOUBLE_EQ(out.vx, 1.0);
  EXPECT_DOUBLE_EQ(out.vy, 0.2);
  EXPECT_DOUBLE_EQ(out.omega, 0.5);
  EXPECT_FALSE(guard.status().limited);
  EXPECT_FALSE(guard.status().slow);
}

TEST(VelocityGuardTest, DisabledKeepsCommand)
{
  VelocityGuardParams params;
  params.enabled = false;
  VelocityGuard guard(params);
  const auto out = guard.apply({1.0, 0.0, 0.5}, line(0.4, -0.5, 0.4, 0.5), kDt);
  EXPECT_DOUBLE_EQ(out.vx, 1.0);
  EXPECT_DOUBLE_EQ(out.omega, 0.5);
}

TEST(VelocityGuardTest, AllowedApproachSpeedStopsAtStopRadius)
{
  VelocityGuardParams params;
  params.stop_radius = 0.6;
  params.brake_decel = 1.5;
  params.latency_s = 0.15;
  VelocityGuard guard(params);
  EXPECT_DOUBLE_EQ(guard.allowed_approach_speed(0.5), 0.0);
  EXPECT_DOUBLE_EQ(guard.allowed_approach_speed(0.6), 0.0);
  // v * t + v^2 / (2 a) must equal the gap.
  for (const double distance : {0.7, 1.0, 1.5}) {
    const double v = guard.allowed_approach_speed(distance);
    EXPECT_NEAR(v * 0.15 + v * v / 3.0, distance - 0.6, 1e-9);
  }
  EXPECT_NEAR(guard.allowed_approach_speed(1.0), 0.893, 1e-3);
}

// Head-on wall beyond the slow radius: only the approach speed is limited.
TEST(VelocityGuardTest, WallAheadLimitsApproachSpeed)
{
  VelocityGuard guard;
  const auto out = guard.apply({1.0, 0.0, 0.0}, line(1.0, -1.0, 1.0, 1.0), kDt);
  EXPECT_FALSE(guard.status().slow);
  EXPECT_TRUE(guard.status().limited);
  EXPECT_NEAR(out.vx, guard.allowed_approach_speed(1.0), 0.02);
  EXPECT_NEAR(guard.status().nearest_distance, 1.0, 0.01);
}

// Wall within the stop radius ahead: no forward motion, backing away is allowed.
TEST(VelocityGuardTest, WallInsideStopRadiusBlocksApproachButNotRetreat)
{
  VelocityGuard guard;
  const auto wall = line(0.5, -1.0, 0.5, 1.0);

  auto out = guard.apply({0.8, 0.0, 0.0}, wall, kDt);
  EXPECT_TRUE(guard.status().slow);
  EXPECT_LE(out.vx, 1e-6);

  out = guard.apply({-0.8, 0.0, 0.0}, wall, kDt);
  EXPECT_NEAR(out.vx, -0.3, 1e-9);  // slow-mode cap
}

// 2026-12-20 20:01:12-15: the robot ran at 1 m/s with a wall 0.46-0.6 m to
// its left and scraped it. The guard slows down and steers away from the wall.
TEST(VelocityGuardTest, ParallelWallSlowsAndSteersAway)
{
  VelocityGuard guard;
  const auto wall = line(-1.5, 0.5, 1.5, 0.5, 0.4, 600);
  const auto out = guard.apply({1.0, 0.1, 0.8}, wall, kDt);
  EXPECT_TRUE(guard.status().slow);
  EXPECT_LE(speed(out), 0.3 + 1e-9);
  EXPECT_LE(std::abs(out.omega), 0.3 + 1e-9);
  EXPECT_GT(out.vx, 0.0);   // still moves forward
  EXPECT_LT(out.vy, 0.0);   // and away from the wall
  // No velocity toward any wall point within the stop radius.
  for (const auto & p : wall) {
    const double d = std::hypot(p.x(), p.y());
    if (d < 0.6) {
      EXPECT_LE((p.x() * out.vx + p.y() * out.vy) / d, 1e-3);
    }
  }
}

// 2026-12-20 20:01:15: the robot reached the tracked person. The person's
// points count even though NMPC ignores points around its target.
TEST(VelocityGuardTest, PersonAheadStopsApproach)
{
  VelocityGuard guard;
  std::vector<Eigen::Vector3d> person;
  for (int i = 0; i < 20; ++i) {
    for (const double z : {0.2, 0.4, 1.0, 1.4}) {
      person.emplace_back(0.55, -0.15 + 0.015 * i, z);
    }
  }
  const auto out = guard.apply({0.6, -0.2, 0.0}, person, kDt);
  EXPECT_LE(out.vx, 1e-6);
}

TEST(VelocityGuardTest, SingleNoisyPointIsIgnored)
{
  VelocityGuard guard;
  const std::vector<Eigen::Vector3d> noise{{0.35, 0.0, 0.16}};
  const auto out = guard.apply({1.0, 0.0, 0.0}, noise, kDt);
  EXPECT_DOUBLE_EQ(out.vx, 1.0);
  EXPECT_FALSE(guard.status().obstacle);
}

TEST(VelocityGuardTest, PointsOutsideHeightBandOrInsideRobotAreIgnored)
{
  VelocityGuard guard;
  auto points = line(0.4, -0.5, 0.4, 0.5, -0.03);  // floor
  const auto overhead = line(0.4, -0.5, 0.4, 0.5, 2.0);
  points.insert(points.end(), overhead.begin(), overhead.end());
  const auto inside = line(0.05, -0.05, 0.05, 0.05, 0.4);  // within min_range
  points.insert(points.end(), inside.begin(), inside.end());
  const auto out = guard.apply({1.0, 0.0, 0.0}, points, kDt);
  EXPECT_DOUBLE_EQ(out.vx, 1.0);
}

TEST(VelocityGuardTest, SlowModeHoldsAfterObstacleLeaves)
{
  VelocityGuardParams params;
  params.slow_hold_s = 0.5;
  VelocityGuard guard(params);
  const auto side = line(-0.2, 0.5, 0.2, 0.5);

  guard.apply({1.0, 0.0, 0.0}, side, kDt);
  ASSERT_TRUE(guard.status().slow);
  for (int i = 1; i < 10; ++i) {
    const auto out = guard.apply({1.0, 0.0, 0.0}, {}, kDt);
    EXPECT_TRUE(guard.status().slow) << i;
    EXPECT_NEAR(out.vx, 0.3, 1e-9) << i;
  }
  const auto out = guard.apply({1.0, 0.0, 0.0}, {}, kDt);
  EXPECT_FALSE(guard.status().slow);
  EXPECT_DOUBLE_EQ(out.vx, 1.0);
}

// Walls within the stop radius on both sides: forward motion would approach
// both, so translation stops (known limit: gaps narrower than 1.2 m).
TEST(VelocityGuardTest, NarrowGapStopsTranslation)
{
  VelocityGuard guard;
  auto points = line(-1.0, 0.5, 1.5, 0.5, 0.4, 500);
  const auto right = line(-1.0, -0.5, 1.5, -0.5, 0.4, 500);
  points.insert(points.end(), right.begin(), right.end());
  const auto out = guard.apply({1.0, 0.0, 0.0}, points, kDt);
  EXPECT_LE(out.vx, 1e-3);
  EXPECT_NEAR(out.vy, 0.0, 1e-3);
}

TEST(VelocityGuardTest, MotionControllerDeceleratesFromSentCommand)
{
  MotionController controller;
  controller.compute(Velocity3{1.0, 0.0, 0.0}, 1, false, kDt);
  controller.set_last_command({0.3, 0.0, 0.0});
  const auto cmd = controller.compute(std::nullopt, 1, false, kDt);
  EXPECT_EQ(controller.status(), NavStatus::DECEL);
  EXPECT_NEAR(cmd.vx, 0.2, 1e-9);  // 0.3 - decel_rate 2.0 * 0.05
}
