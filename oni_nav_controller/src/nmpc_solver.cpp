#include "oni_nav_controller/nmpc_solver.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

extern "C" {
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_oni_nmpc.h"
}

namespace oni_nav_controller
{

namespace
{
// Parameter layout, mirrored in scripts/generate_nmpc_solver.py.
constexpr int kParamTargetX = 0;
constexpr int kParamTargetY = 1;
constexpr int kParamUPrev = 2;
constexpr int kParamDSafe = 5;
constexpr int kParamObstacleWeight = 6;
constexpr int kParamHeadingWeight = 7;
constexpr int kParamObstacles = 8;
constexpr int kMaxObstacles = (ONI_NMPC_NP - kParamObstacles) / 2;
static_assert(
  kMaxObstacles > 0 && kParamObstacles + 2 * kMaxObstacles == ONI_NMPC_NP,
  "parameter layout does not match the generated solver");
static_assert(
  ONI_NMPC_NBU == 3 && ONI_NMPC_NBX == 1 && ONI_NMPC_NBXN == 1 &&
  ONI_NMPC_NH == 1 + kMaxObstacles && ONI_NMPC_NHN == 1 + kMaxObstacles,
  "apply_limits() expects bounds on (ax, ay, alpha), omega, vx^2+vy^2 "
  "and one soft distance keep-out per obstacle slot");
// Unused obstacle slots are parked far away, where they cost nothing.
constexpr double kParkedObstacle = 1.0e3;

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool non_negative(double value)
{
  return std::isfinite(value) && value >= 0.0;
}

void limit_speed(double & vx, double & vy, double v_max)
{
  const double speed = std::hypot(vx, vy);
  if (speed > v_max) {
    vx *= v_max / speed;
    vy *= v_max / speed;
  }
}
}  // namespace

struct NmpcSolver::AcadosCapsule
{
  oni_nmpc_solver_capsule * capsule{nullptr};
  ocp_nlp_config * nlp_config{nullptr};
  ocp_nlp_dims * nlp_dims{nullptr};
  ocp_nlp_in * nlp_in{nullptr};
  ocp_nlp_out * nlp_out{nullptr};
  ocp_nlp_solver * nlp_solver{nullptr};
  void * nlp_opts{nullptr};
};

NmpcSolver::NmpcSolver()
: obstacle_model_(params_)
{
}

NmpcSolver::~NmpcSolver()
{
  if (acados_ && acados_->capsule) {
    oni_nmpc_acados_free(acados_->capsule);
    oni_nmpc_acados_free_capsule(acados_->capsule);
  }
}

bool NmpcSolver::initialize(const NmpcParams & params)
{
  if (!positive(params.v_max) || !positive(params.omega_max) ||
    !positive(params.a_max) || !positive(params.alpha_max) ||
    !non_negative(params.d_safe) || !non_negative(params.obstacle_weight) ||
    !non_negative(params.heading_weight))
  {
    return false;
  }

  params_ = params;
  obstacle_model_ = ObstacleModel(params_);

  acados_ = std::make_unique<AcadosCapsule>();
  acados_->capsule = oni_nmpc_acados_create_capsule();
  if (!acados_->capsule) {
    return false;
  }

  const int status = oni_nmpc_acados_create_with_discretization(
    acados_->capsule, ONI_NMPC_N, nullptr);
  if (status != 0) {
    return false;
  }

  acados_->nlp_config = oni_nmpc_acados_get_nlp_config(acados_->capsule);
  acados_->nlp_dims = oni_nmpc_acados_get_nlp_dims(acados_->capsule);
  acados_->nlp_in = oni_nmpc_acados_get_nlp_in(acados_->capsule);
  acados_->nlp_out = oni_nmpc_acados_get_nlp_out(acados_->capsule);
  acados_->nlp_solver = oni_nmpc_acados_get_nlp_solver(acados_->capsule);
  acados_->nlp_opts = oni_nmpc_acados_get_nlp_opts(acados_->capsule);

  int rti_phase = 0;  // preparation and feedback in one call
  ocp_nlp_solver_opts_set(acados_->nlp_config, acados_->nlp_opts, "rti_phase", &rti_phase);

  apply_limits();
  prev_x_.assign((ONI_NMPC_N + 1) * ONI_NMPC_NX, 0.0);
  prev_u_.assign(ONI_NMPC_N * ONI_NMPC_NU, 0.0);
  guess_path_.assign(ONI_NMPC_N + 1, Eigen::Vector2d::Zero());
  ready_ = true;
  return true;
}

void NmpcSolver::set_target(const Target2D & target)
{
  target_ = target;
}

void NmpcSolver::set_obstacles(const std::vector<Eigen::Vector3d> & lidar_points_base)
{
  obstacles_ = obstacle_model_.build_obstacle_set(lidar_points_base, target_);
}

void NmpcSolver::set_initial_state(const StateVector & x0)
{
  x0_ = x0;
  // A measured velocity above the limits (odometry noise, a push) could leave
  // stage 1 out of reach and make the QP infeasible.
  limit_speed(x0_(VX), x0_(VY), params_.v_max);
  x0_(OMEGA) = std::clamp(x0_(OMEGA), -params_.omega_max, params_.omega_max);
}

bool NmpcSolver::solve()
{
  if (!ready_ || !acados_ || !target_.valid) {
    return false;
  }

  set_state_constraints(x0_);
  initialize_guess();
  active_obstacles_ = obstacle_model_.select_near_path(obstacles_, guess_path_, kMaxObstacles);
  update_parameters();

  last_status_ = oni_nmpc_acados_solve(acados_->capsule);
  if (last_status_ != ACADOS_SUCCESS || !store_solution()) {
    if (last_status_ == ACADOS_SUCCESS) {
      last_status_ = ACADOS_NAN_DETECTED;
    }
    reset_warm_start();
    return false;
  }

  // RTI only sees the speed limit linearized, so it can be slightly exceeded.
  const double * x1 = &prev_x_[ONI_NMPC_NX];
  velocity_out_.vx = x1[VX];
  velocity_out_.vy = x1[VY];
  limit_speed(velocity_out_.vx, velocity_out_.vy, params_.v_max);
  velocity_out_.omega = std::clamp(x1[OMEGA], -params_.omega_max, params_.omega_max);

  for (int i = 0; i < ONI_NMPC_NU; ++i) {
    u_prev_[i] = prev_u_[i];
  }

  ocp_nlp_get(acados_->nlp_config, acados_->nlp_solver, "cost_value", &last_cost_);
  return true;
}

void NmpcSolver::reset_warm_start()
{
  has_prev_solution_ = false;
  u_prev_ = {0.0, 0.0, 0.0};
}

Velocity3 NmpcSolver::get_first_velocity() const
{
  return velocity_out_;
}

double NmpcSolver::last_cost() const
{
  return last_cost_;
}

int NmpcSolver::last_status() const
{
  return last_status_;
}

bool NmpcSolver::is_ready() const
{
  return ready_;
}

int NmpcSolver::horizon_steps() const
{
  return ONI_NMPC_N;
}

double NmpcSolver::step_time() const
{
  return (acados_ && acados_->nlp_in) ? acados_->nlp_in->Ts[0] : 0.0;
}

const std::vector<Eigen::Vector2d> & NmpcSolver::predicted_path() const
{
  return predicted_path_;
}

const std::vector<Eigen::Vector2d> & NmpcSolver::active_obstacles() const
{
  return active_obstacles_;
}

void NmpcSolver::apply_limits()
{
  double lbu[ONI_NMPC_NBU] = {-params_.a_max, -params_.a_max, -params_.alpha_max};
  double ubu[ONI_NMPC_NBU] = {params_.a_max, params_.a_max, params_.alpha_max};
  double lbx[ONI_NMPC_NBX] = {-params_.omega_max};
  double ubx[ONI_NMPC_NBX] = {params_.omega_max};
  // h[0] = vx^2 + vy^2 (hard); h[1..] = d_safe^2 - ||p-o_i||^2 (soft keep-out).
  double uh[ONI_NMPC_NH];
  uh[0] = params_.v_max * params_.v_max;
  for (int i = 1; i < ONI_NMPC_NH; ++i) {
    uh[i] = 0.0;
  }

  auto * config = acados_->nlp_config;
  auto * dims = acados_->nlp_dims;
  auto * in = acados_->nlp_in;
  for (int stage = 0; stage < ONI_NMPC_N; ++stage) {
    ocp_nlp_constraints_model_set(config, dims, in, stage, "lbu", lbu);
    ocp_nlp_constraints_model_set(config, dims, in, stage, "ubu", ubu);
  }
  // Stage 0 bounds the full state to x0 instead (set_state_constraints).
  for (int stage = 1; stage <= ONI_NMPC_N; ++stage) {
    ocp_nlp_constraints_model_set(config, dims, in, stage, "lbx", lbx);
    ocp_nlp_constraints_model_set(config, dims, in, stage, "ubx", ubx);
    ocp_nlp_constraints_model_set(config, dims, in, stage, "uh", uh);
  }
}

void NmpcSolver::set_state_constraints(const StateVector & x0)
{
  double lbx0[ONI_NMPC_NBX0];
  double ubx0[ONI_NMPC_NBX0];
  for (int i = 0; i < ONI_NMPC_NBX0; ++i) {
    lbx0[i] = x0(i);
    ubx0[i] = x0(i);
  }

  ocp_nlp_constraints_model_set(
    acados_->nlp_config, acados_->nlp_dims, acados_->nlp_in, 0, "lbx", lbx0);
  ocp_nlp_constraints_model_set(
    acados_->nlp_config, acados_->nlp_dims, acados_->nlp_in, 0, "ubx", ubx0);
}

void NmpcSolver::initialize_guess()
{
  constexpr int N = ONI_NMPC_N;
  constexpr int NX = ONI_NMPC_NX;
  constexpr int NU = ONI_NMPC_NU;
  auto * config = acados_->nlp_config;
  auto * dims = acados_->nlp_dims;
  auto * out = acados_->nlp_out;

  double x[NX];
  double u[NU] = {0.0, 0.0, 0.0};

  // The previous solution is shifted by one stage and re-expressed relative to
  // its stage-1 pose, where the robot should be now (base_link moves with it).
  const double * pose1 = &prev_x_[NX];
  const double c = std::cos(pose1[THETA]);
  const double s = std::sin(pose1[THETA]);

  for (int stage = 0; stage <= N; ++stage) {
    if (stage == 0 || !has_prev_solution_) {
      for (int i = 0; i < NX; ++i) {
        x[i] = x0_(i);
      }
    } else {
      const double * src = &prev_x_[std::min(stage + 1, N) * NX];
      const double dx = src[X] - pose1[X];
      const double dy = src[Y] - pose1[Y];
      x[X] = c * dx + s * dy;
      x[Y] = -s * dx + c * dy;
      x[THETA] = src[THETA] - pose1[THETA];
      x[VX] = src[VX];
      x[VY] = src[VY];
      x[OMEGA] = src[OMEGA];
    }
    ocp_nlp_out_set(config, dims, out, stage, "x", x);
    guess_path_[stage] = Eigen::Vector2d(x[X], x[Y]);

    if (stage < N) {
      if (has_prev_solution_) {
        const double * src_u = &prev_u_[std::min(stage + 1, N - 1) * NU];
        std::copy(src_u, src_u + NU, u);
      }
      ocp_nlp_out_set(config, dims, out, stage, "u", u);
    }
  }
}

void NmpcSolver::update_parameters()
{
  double p[ONI_NMPC_NP];
  p[kParamTargetX] = target_.x;
  p[kParamTargetY] = target_.y;
  for (int i = 0; i < 3; ++i) {
    p[kParamUPrev + i] = u_prev_[i];
  }
  p[kParamDSafe] = params_.d_safe;
  p[kParamObstacleWeight] = params_.obstacle_weight;
  p[kParamHeadingWeight] = params_.heading_weight;
  for (int i = 0; i < kMaxObstacles; ++i) {
    const bool used = i < static_cast<int>(active_obstacles_.size());
    p[kParamObstacles + 2 * i] = used ? active_obstacles_[i].x() : kParkedObstacle;
    p[kParamObstacles + 2 * i + 1] = used ? active_obstacles_[i].y() : kParkedObstacle;
  }

  for (int stage = 0; stage <= ONI_NMPC_N; ++stage) {
    oni_nmpc_acados_update_params(acados_->capsule, stage, p, ONI_NMPC_NP);
  }
}

bool NmpcSolver::store_solution()
{
  constexpr int N = ONI_NMPC_N;
  constexpr int NX = ONI_NMPC_NX;
  constexpr int NU = ONI_NMPC_NU;
  auto * config = acados_->nlp_config;
  auto * dims = acados_->nlp_dims;
  auto * out = acados_->nlp_out;

  for (int stage = 0; stage <= N; ++stage) {
    ocp_nlp_out_get(config, dims, out, stage, "x", &prev_x_[stage * NX]);
    if (stage < N) {
      ocp_nlp_out_get(config, dims, out, stage, "u", &prev_u_[stage * NU]);
    }
  }

  const auto finite = [](double value) {return std::isfinite(value);};
  if (!std::all_of(prev_x_.begin(), prev_x_.end(), finite) ||
    !std::all_of(prev_u_.begin(), prev_u_.end(), finite))
  {
    return false;
  }

  predicted_path_.resize(N + 1);
  for (int stage = 0; stage <= N; ++stage) {
    predicted_path_[stage] = Eigen::Vector2d(prev_x_[stage * NX + X], prev_x_[stage * NX + Y]);
  }
  has_prev_solution_ = true;
  return true;
}

}  // namespace oni_nav_controller
