#ifndef ONI_NAV_CONTROLLER__NMPC_SOLVER_HPP_
#define ONI_NAV_CONTROLLER__NMPC_SOLVER_HPP_

#include <array>
#include <memory>
#include <vector>

#include "oni_nav_controller/obstacle_model.hpp"
#include "oni_nav_controller/types.hpp"

namespace oni_nav_controller
{

class NmpcSolver
{
public:
  NmpcSolver();
  ~NmpcSolver();

  NmpcSolver(const NmpcSolver &) = delete;
  NmpcSolver & operator=(const NmpcSolver &) = delete;

  // Fails if a limit is not positive or a weight is negative. horizon_N and dt
  // are fixed by the generated code and are not read here.
  bool initialize(const NmpcParams & params);
  void set_target(const Target2D & target);
  void set_obstacles(const std::vector<Eigen::Vector3d> & lidar_points_base);
  // Velocities above the limits are clipped to them.
  void set_initial_state(const StateVector & x0);
  bool solve();
  // Call when a control cycle skips solve(): the shifted previous solution is
  // only a valid initial guess for the very next cycle.
  void reset_warm_start();
  Velocity3 get_first_velocity() const;
  double last_cost() const;
  int last_status() const;
  bool is_ready() const;
  int horizon_steps() const;
  double step_time() const;
  // base_link positions of the last successful solve, stages 0..N.
  const std::vector<Eigen::Vector2d> & predicted_path() const;
  const std::vector<Eigen::Vector2d> & active_obstacles() const;

private:
  void apply_limits();
  void set_state_constraints(const StateVector & x0);
  void initialize_guess();
  void update_parameters();
  bool store_solution();

  NmpcParams params_;
  ObstacleModel obstacle_model_;
  Target2D target_;
  std::vector<Eigen::Vector2d> obstacles_;
  std::vector<Eigen::Vector2d> active_obstacles_;
  std::vector<Eigen::Vector2d> guess_path_;
  std::vector<Eigen::Vector2d> predicted_path_;
  std::vector<double> prev_x_;
  std::vector<double> prev_u_;
  bool has_prev_solution_{false};
  StateVector x0_{StateVector::Zero()};
  Velocity3 velocity_out_;
  std::array<double, 3> u_prev_{ {0.0, 0.0, 0.0} };
  double last_cost_{0.0};
  int last_status_{0};
  bool ready_{false};

  struct AcadosCapsule;
  std::unique_ptr<AcadosCapsule> acados_;
};

}  // namespace oni_nav_controller

#endif  // ONI_NAV_CONTROLLER__NMPC_SOLVER_HPP_
