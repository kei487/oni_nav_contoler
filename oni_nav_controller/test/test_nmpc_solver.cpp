#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "oni_nav_controller/nmpc_solver.hpp"

using oni_nav_controller::NmpcParams;
using oni_nav_controller::NmpcSolver;
using oni_nav_controller::StateVector;
using oni_nav_controller::Target2D;
using oni_nav_controller::VX;
using oni_nav_controller::VY;
using oni_nav_controller::OMEGA;

namespace
{

struct RunResult
{
  double min_clearance{std::numeric_limits<double>::infinity()};
  double final_target_distance{0.0};
  double max_speed{0.0};
  // Largest |bearing| of the target after the first second, while farther than 0.6 m [rad].
  double max_late_bearing{0.0};
  int failures{0};
};

// Closed loop at 20 Hz: the robot follows the commanded body velocity exactly,
// and the target and obstacle points are re-expressed in base_link every cycle.
RunResult run_closed_loop(
  const NmpcParams & params, const Eigen::Vector2d & target_world,
  const std::vector<Eigen::Vector2d> & obstacles_world, int steps)
{
  NmpcSolver solver;
  RunResult result;
  if (!solver.initialize(params)) {
    result.failures = steps;
    return result;
  }

  constexpr double dt = 0.05;
  Eigen::Vector2d position = Eigen::Vector2d::Zero();
  double heading = 0.0;
  double vx = 0.0;
  double vy = 0.0;
  double omega = 0.0;

  for (int step = 0; step < steps; ++step) {
    const Eigen::Rotation2Dd world_to_body(-heading);
    const Eigen::Vector2d target_body = world_to_body * (target_world - position);
    if (step * dt >= 1.0 && target_body.norm() > 0.6) {
      result.max_late_bearing = std::max(
        result.max_late_bearing, std::abs(std::atan2(target_body.y(), target_body.x())));
    }
    Target2D target;
    target.x = target_body.x();
    target.y = target_body.y();
    target.valid = true;

    std::vector<Eigen::Vector3d> points;
    for (const auto & obstacle : obstacles_world) {
      const Eigen::Vector2d p = world_to_body * (obstacle - position);
      points.emplace_back(p.x(), p.y(), 0.5);
    }

    StateVector x0 = StateVector::Zero();
    x0(VX) = vx;
    x0(VY) = vy;
    x0(OMEGA) = omega;

    solver.set_target(target);
    solver.set_obstacles(points);
    solver.set_initial_state(x0);
    if (solver.solve()) {
      const auto cmd = solver.get_first_velocity();
      vx = cmd.vx;
      vy = cmd.vy;
      omega = cmd.omega;
    } else {
      ++result.failures;
      vx = vy = omega = 0.0;
    }

    result.max_speed = std::max(result.max_speed, std::hypot(vx, vy));
    position += Eigen::Rotation2Dd(heading) * Eigen::Vector2d(vx, vy) * dt;
    heading += omega * dt;
    for (const auto & obstacle : obstacles_world) {
      result.min_clearance = std::min(result.min_clearance, (obstacle - position).norm());
    }
  }
  result.final_target_distance = (target_world - position).norm();
  return result;
}

}  // namespace

TEST(NmpcSolverTest, SolvesTowardTarget)
{
  NmpcParams params;
  NmpcSolver solver;
  ASSERT_TRUE(solver.initialize(params));

  StateVector x0 = StateVector::Zero();
  solver.set_initial_state(x0);

  Target2D target;
  target.x = 2.0;
  target.y = 0.0;
  target.valid = true;
  solver.set_target(target);
  solver.set_obstacles({});

  ASSERT_TRUE(solver.solve());
  const auto vel = solver.get_first_velocity();
  EXPECT_GT(vel.vx, 0.0);
}

TEST(NmpcSolverTest, RejectsInvalidTarget)
{
  NmpcSolver solver;
  ASSERT_TRUE(solver.initialize(NmpcParams{}));
  solver.set_initial_state(StateVector::Zero());

  Target2D target;
  target.valid = false;
  solver.set_target(target);

  EXPECT_FALSE(solver.solve());
}

TEST(NmpcSolverTest, RejectsInvalidParameters)
{
  NmpcParams zero_speed;
  zero_speed.v_max = 0.0;
  NmpcSolver solver_a;
  EXPECT_FALSE(solver_a.initialize(zero_speed));

  NmpcParams nan_accel;
  nan_accel.a_max = std::numeric_limits<double>::quiet_NaN();
  NmpcSolver solver_b;
  EXPECT_FALSE(solver_b.initialize(nan_accel));

  NmpcParams negative_heading;
  negative_heading.heading_weight = -1.0;
  NmpcSolver solver_c;
  EXPECT_FALSE(solver_c.initialize(negative_heading));
}

TEST(NmpcSolverTest, RuntimeSpeedLimitIsApplied)
{
  const Eigen::Vector2d far_target(5.0, 0.0);

  NmpcParams slow;
  slow.v_max = 0.3;
  const auto limited = run_closed_loop(slow, far_target, {}, 40);
  EXPECT_EQ(limited.failures, 0);
  EXPECT_LE(limited.max_speed, 0.3 + 1e-9);
  EXPECT_GT(limited.max_speed, 0.25);

  const auto nominal = run_closed_loop(NmpcParams{}, far_target, {}, 40);
  EXPECT_EQ(nominal.failures, 0);
  EXPECT_GT(nominal.max_speed, 0.6);
}

TEST(NmpcSolverTest, LimitsCombinedSpeedDiagonally)
{
  // Without the heading cost the robot keeps its heading and moves at 45
  // degrees in the body frame, where per-axis limits would allow sqrt(2) * v_max.
  NmpcParams params;
  params.heading_weight = 0.0;
  const auto result = run_closed_loop(params, Eigen::Vector2d(4.0, 4.0), {}, 60);
  EXPECT_EQ(result.failures, 0);
  EXPECT_LE(result.max_speed, params.v_max + 1e-9);
  EXPECT_GT(result.max_speed, 0.95 * params.v_max);
}

TEST(NmpcSolverTest, TurnsToFaceTarget)
{
  const Eigen::Vector2d target(2.5, 2.5);  // 45 degrees to the left

  const auto facing = run_closed_loop(NmpcParams{}, target, {}, 80);
  EXPECT_EQ(facing.failures, 0);
  EXPECT_LT(facing.max_late_bearing, 15.0 * M_PI / 180.0);
  EXPECT_LT(facing.final_target_distance, 0.1);

  NmpcParams no_heading;
  no_heading.heading_weight = 0.0;
  const auto fixed = run_closed_loop(no_heading, target, {}, 80);
  EXPECT_EQ(fixed.failures, 0);
  EXPECT_GT(fixed.max_late_bearing, 40.0 * M_PI / 180.0);
}

TEST(NmpcSolverTest, ClipsMeasuredVelocityAboveLimits)
{
  // One step of acceleration cannot bring these back within the limits, so
  // without clipping stage 1 would be infeasible.
  NmpcParams params;
  NmpcSolver solver;
  ASSERT_TRUE(solver.initialize(params));

  StateVector x0 = StateVector::Zero();
  x0(VX) = 1.6;
  x0(OMEGA) = 2.5;
  solver.set_initial_state(x0);
  Target2D target;
  target.x = 3.0;
  target.y = 0.0;
  target.valid = true;
  solver.set_target(target);
  solver.set_obstacles({});

  ASSERT_TRUE(solver.solve()) << "acados status " << solver.last_status();
  const auto vel = solver.get_first_velocity();
  EXPECT_LE(std::hypot(vel.vx, vel.vy), params.v_max + 1e-9);
  EXPECT_LE(std::abs(vel.omega), params.omega_max + 1e-9);
}

TEST(NmpcSolverTest, AvoidsPoleOnStraightPath)
{
  // A thin pole just off the straight line to the target.
  const Eigen::Vector2d target(3.0, 0.0);
  std::vector<Eigen::Vector2d> pole;
  for (int i = 0; i < 8; ++i) {
    const double angle = i * M_PI / 4.0;
    pole.emplace_back(1.5 + 0.04 * std::cos(angle), 0.1 + 0.04 * std::sin(angle));
  }

  NmpcParams params;
  const auto avoided = run_closed_loop(params, target, pole, 120);
  EXPECT_EQ(avoided.failures, 0);
  // Soft barrier cost + Acados soft keep-out at d_safe (default 0.55).
  EXPECT_GT(avoided.min_clearance, 0.40);
  EXPECT_LT(avoided.final_target_distance, 0.3);

  // Keep-out constraint still steers around the pole when the barrier weight is 0.
  params.obstacle_weight = 0.0;
  const auto constraint_only = run_closed_loop(params, target, pole, 120);
  EXPECT_EQ(constraint_only.failures, 0);
  EXPECT_GT(constraint_only.min_clearance, 0.40);
  EXPECT_LT(constraint_only.final_target_distance, 0.3);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
