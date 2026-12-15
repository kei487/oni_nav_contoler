#!/usr/bin/env python3
"""Generate Acados NMPC solver C code for oni_nav_controller."""

import os
import sys

import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
from casadi import SX, cos, fmax, sin, sqrt, vertcat

# Cost weights, horizon and the number of obstacle slots are compiled in.
# Limits, D_SAFE, W_OBSTACLE and W_HEADING are only defaults:
# nav_controller_node sets them from nav_controller.yaml at runtime.
Q_XY = 10.0
R_VAL = 0.1
S_VAL = 1.0
D_SAFE = 0.55
W_OBSTACLE = 300.0
W_HEADING = 100.0
# Soft keep-out slack penalties (compiled). Upper slack is the keep-out violation.
# Large enough to dominate tracking (Q_XY=10) at high speed, but still QP-feasible.
ZL_OBS = 100.0
ZU_OBS = 2500.0
ZL_OBS_L1 = 10.0
ZU_OBS_L1 = 250.0
# Keeps the heading cost smooth at the target [m^2].
HEADING_EPS_SQ = 0.0025
# The heading cost fades out within about this distance of the target, or it
# would hold the robot back from reaching it [m^2].
HEADING_FADE_SQ = 0.09

V_MAX = 1.0
OMEGA_MAX = 2.0
A_MAX = 2.0
ALPHA_MAX = 4.0

N_HORIZON = 20
DT = 0.05

# acados treats bounds at or beyond this value as absent.
ACADOS_INFTY = 1.0e10

# Parameter layout (mirrored in src/nmpc_solver.cpp):
#   tx, ty, u_prev(3), d_safe, w_obstacle, w_heading, then N_OBSTACLES (x, y) pairs
N_OBSTACLES = 16
NP_FIXED = 8
NP_TOTAL = NP_FIXED + 2 * N_OBSTACLES
# Unused obstacle slots are parked this far away so that they cost nothing.
OBSTACLE_PARKED = 1.0e3


def heading_cost(x, p):
    """w_heading * (1 - cos) of the angle between the heading and the target direction."""
    dx = p[0] - x[0]
    dy = p[1] - x[1]
    d_sq = dx * dx + dy * dy
    forward = cos(x[2]) * dx + sin(x[2]) * dy
    misalignment = 1 - forward / sqrt(d_sq + HEADING_EPS_SQ)
    return p[7] * misalignment * d_sq / (d_sq + HEADING_FADE_SQ)


def obstacle_cost(px, py, p):
    d_safe = p[5]
    w_obstacle = p[6]
    cost = 0
    for i in range(N_OBSTACLES):
        dx = px - p[NP_FIXED + 2 * i]
        dy = py - p[NP_FIXED + 2 * i + 1]
        d_sq = dx * dx + dy * dy
        d = sqrt(d_sq + 1e-6)
        cost += w_obstacle * fmax(0, d_safe - d) ** 2 / (d_sq + 0.01)
    return cost


def obstacle_h_constraints(px, py, p):
    """Distance keep-out residual: d_safe^2 - ||p - o_i||^2 (<= 0 when satisfied).

    Implemented as Acados soft constraints so the QP stays feasible when the
    robot is already inside the keep-out or the nonconvex set needs a detour.
    Unused slots are parked far away and stay inactive.
    """
    d_safe = p[5]
    d_safe_sq = d_safe * d_safe
    constraints = []
    for i in range(N_OBSTACLES):
        dx = px - p[NP_FIXED + 2 * i]
        dy = py - p[NP_FIXED + 2 * i + 1]
        constraints.append(d_safe_sq - (dx * dx + dy * dy))
    return constraints


def export_oni_nmpc_model() -> AcadosModel:
    model = AcadosModel()
    model.name = "oni_nmpc"

    x = SX.sym("x", 6)  # px, py, theta, vx, vy, omega
    u = SX.sym("u", 3)  # ax, ay, alpha
    p = SX.sym("p", NP_TOTAL)

    theta = x[2]
    vx = x[3]
    vy = x[4]
    omega = x[5]

    x_dot = vertcat(
        vx * cos(theta) - vy * sin(theta),
        vx * sin(theta) + vy * cos(theta),
        omega,
        u[0],
        u[1],
        u[2],
    )

    target_x = p[0]
    target_y = p[1]
    u_prev = p[2:5]

    tracking = Q_XY * ((x[0] - target_x) ** 2 + (x[1] - target_y) ** 2)
    control_cost = R_VAL * (u[0] ** 2 + u[1] ** 2 + u[2] ** 2)
    smooth_cost = S_VAL * (
        (u[0] - u_prev[0]) ** 2 + (u[1] - u_prev[1]) ** 2 + (u[2] - u_prev[2]) ** 2
    )
    obstacles = obstacle_cost(x[0], x[1], p)
    # The camera looks forward, so the target has to stay in front.
    heading = heading_cost(x, p)

    model.f_expl_expr = x_dot
    model.x = x
    model.u = u
    model.p = p
    model.cost_expr_ext_cost = tracking + control_cost + smooth_cost + obstacles + heading
    model.cost_expr_ext_cost_e = tracking + obstacles + heading

    # Speed disk + per-obstacle distance keep-out residuals.
    # Bounding vx/vy separately would allow sqrt(2) * V_MAX diagonally.
    obs_h = obstacle_h_constraints(x[0], x[1], p)
    model.con_h_expr = vertcat(vx ** 2 + vy ** 2, *obs_h)
    model.con_h_expr_e = vertcat(vx ** 2 + vy ** 2, *obs_h)

    return model


def create_ocp() -> AcadosOcp:
    ocp = AcadosOcp()
    model = export_oni_nmpc_model()
    ocp.model = model

    ocp.dims.N = N_HORIZON
    ocp.solver_options.tf = N_HORIZON * DT

    ocp.cost.cost_type = "EXTERNAL"
    ocp.cost.cost_type_e = "EXTERNAL"

    nx = 6
    nu = 3

    ocp.dims.np = NP_TOTAL
    ocp.parameter_values = np.concatenate([
        np.zeros(5),
        [D_SAFE, W_OBSTACLE, W_HEADING],
        np.full(2 * N_OBSTACLES, OBSTACLE_PARKED),
    ])

    # Control bounds
    ocp.constraints.lbu = np.array([-A_MAX, -A_MAX, -ALPHA_MAX])
    ocp.constraints.ubu = np.array([A_MAX, A_MAX, ALPHA_MAX])
    ocp.constraints.idxbu = np.arange(nu)

    # Angular velocity bound; translation is limited by con_h_expr.
    ocp.constraints.idxbx = np.array([5])
    ocp.constraints.lbx = np.array([-OMEGA_MAX])
    ocp.constraints.ubx = np.array([OMEGA_MAX])

    ocp.constraints.idxbx_e = np.array([5])
    ocp.constraints.lbx_e = np.array([-OMEGA_MAX])
    ocp.constraints.ubx_e = np.array([OMEGA_MAX])

    # h[0]: vx^2 + vy^2 <= V_MAX^2 (hard)
    # h[1:]: d_safe^2 - d_i^2 <= 0 (soft keep-out — nonconvex but always feasible)
    nh = 1 + N_OBSTACLES
    ocp.constraints.lh = np.full(nh, -ACADOS_INFTY)
    ocp.constraints.uh = np.concatenate([[V_MAX ** 2], np.zeros(N_OBSTACLES)])
    ocp.constraints.lh_e = np.full(nh, -ACADOS_INFTY)
    ocp.constraints.uh_e = np.concatenate([[V_MAX ** 2], np.zeros(N_OBSTACLES)])

    # Soften only the obstacle residuals (indices 1..N_OBSTACLES), not speed.
    ocp.constraints.idxsh = np.arange(1, nh)
    ocp.constraints.idxsh_e = np.arange(1, nh)
    ns = N_OBSTACLES
    ocp.cost.Zl = ZL_OBS * np.ones(ns)
    ocp.cost.Zu = ZU_OBS * np.ones(ns)
    ocp.cost.zl = ZL_OBS_L1 * np.ones(ns)
    ocp.cost.zu = ZU_OBS_L1 * np.ones(ns)
    ocp.cost.Zl_e = ZL_OBS * np.ones(ns)
    ocp.cost.Zu_e = ZU_OBS * np.ones(ns)
    ocp.cost.zl_e = ZL_OBS_L1 * np.ones(ns)
    ocp.cost.zu_e = ZU_OBS_L1 * np.ones(ns)

    ocp.constraints.x0 = np.zeros(nx)

    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = "EXACT"
    # The obstacle cost is non-convex; HPIPM needs a positive definite Hessian.
    ocp.solver_options.regularize_method = "MIRROR"
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.sim_method_num_stages = 4
    ocp.solver_options.sim_method_num_steps = 1
    ocp.solver_options.nlp_solver_type = "SQP_RTI"
    ocp.solver_options.nlp_solver_max_iter = 10
    ocp.solver_options.print_level = 0

    return ocp


def main() -> int:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    pkg_dir = os.path.dirname(script_dir)
    output_dir = os.path.join(pkg_dir, "acados_generated")
    os.makedirs(output_dir, exist_ok=True)

    ocp = create_ocp()
    # acados defaults to ./c_generated_code relative to the current directory
    ocp.code_export_directory = os.path.join(pkg_dir, "c_generated_code")
    json_path = os.path.join(output_dir, "oni_nmpc.json")

    AcadosOcpSolver.generate(ocp, json_file=json_path, simulink_opts=None, cmake_builder=None)
    print(f"Generated NMPC solver in: {ocp.code_export_directory} (json: {json_path})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
