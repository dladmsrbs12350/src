#!/usr/bin/env python3
"""
MPCC acados solver code generator.

Generates a C solver for the MPCC problem using the kinematic bicycle model.
The generated code is placed in ../acados_codegen/generated/.

Run from repo root:
    cd mpcc_ros2 && python3 acados_codegen/generate_solver.py

Requirements:
    pip install casadi acados-template (from source)
"""

import os
import sys
import numpy as np
from casadi import SX, vertcat, cos, sin, tan, atan2, sqrt, norm_2

# Point acados_template to the acados installation
ACADOS_ROOT = os.environ.get("ACADOS_SOURCE_DIR", "/usr/local/acados")
os.environ.setdefault("ACADOS_SOURCE_DIR", ACADOS_ROOT)

try:
    from acados_template import (
        AcadosModel, AcadosOcp, AcadosOcpSolver, AcadosSimSolver
    )
except ImportError as e:
    sys.exit(f"ERROR: acados_template not found. {e}\n"
             "Install with: pip3 install /path/to/acados/interfaces/acados_template")

# ── Output directory ──────────────────────────────────────────────────────

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OUTPUT_DIR = os.path.join(SCRIPT_DIR, "generated")
os.makedirs(OUTPUT_DIR, exist_ok=True)

# ── Model parameters ──────────────────────────────────────────────────────

L_F = 0.606  # front axle to CoM [m]  — ERP-42 wheelbase 1.212 m / 2
L_R = 0.606  # rear axle to CoM [m]

# ── MPCC problem dimensions ───────────────────────────────────────────────

NX = 6   # [X, Y, phi, v, delta, theta]
NU = 3   # [a, delta_dot, v_theta]
NP = 3   # online parameters per stage: [X_ref, Y_ref, psi_ref]


def create_model() -> AcadosModel:
    """Kinematic bicycle model with path progress."""
    model = AcadosModel()
    model.name = "mpcc"

    # State
    X      = SX.sym("X")
    Y      = SX.sym("Y")
    phi    = SX.sym("phi")
    v      = SX.sym("v")
    delta  = SX.sym("delta")
    theta  = SX.sym("theta")
    x = vertcat(X, Y, phi, v, delta, theta)

    # Input
    a          = SX.sym("a")
    delta_dot  = SX.sym("delta_dot")
    v_theta    = SX.sym("v_theta")
    u = vertcat(a, delta_dot, v_theta)

    # Online parameters (path reference at current theta)
    X_ref   = SX.sym("X_ref")
    Y_ref   = SX.sym("Y_ref")
    psi_ref = SX.sym("psi_ref")
    p = vertcat(X_ref, Y_ref, psi_ref)

    # Slip angle (kinematic bicycle)
    beta = atan2(L_R * tan(delta), L_F + L_R)

    # Continuous-time dynamics
    f_expl = vertcat(
        v * cos(phi + beta),   # Ẋ
        v * sin(phi + beta),   # Ẏ
        v / L_R * sin(beta),   # φ̇
        a,                     # v̇
        delta_dot,             # δ̇
        v_theta,               # θ̇
    )

    model.x     = x
    model.u     = u
    model.p     = p
    model.f_expl_expr = f_expl
    model.f_impl_expr = f_expl - SX.sym("xdot", NX)  # for implicit integrators

    # Linearized contouring and lag errors (for cost)
    e_c = -sin(psi_ref) * (X - X_ref) + cos(psi_ref) * (Y - Y_ref)
    e_l =  cos(psi_ref) * (X - X_ref) + sin(psi_ref) * (Y - Y_ref)
    model.cost_y_expr = vertcat(e_c, e_l, v_theta, a, delta_dot)
    model.cost_y_expr_e = vertcat(e_c, e_l)  # terminal: no inputs

    model.con_h_expr   = vertcat()  # nonlinear path constraints added below

    return model


def create_ocp(model: AcadosModel) -> AcadosOcp:
    """Configure the Optimal Control Problem."""
    N  = 20     # horizon
    dt = 0.05   # sampling time [s]

    # Cost weights — tuned for ERP-42 (must match config/mpcc_params.yaml)
    Q_C  = 100.0  # contouring error
    Q_L  =  20.0  # lag error
    # Progress maximization: set W[2,2] > 0 and yref[2] = V_THETA_REF >> v_max.
    # NONLINEAR_LS cost: Q_V * (v_theta - V_THETA_REF)^2 → solver pushes v_theta
    # toward V_THETA_REF, which is set above the physical speed limit so the
    # constraint always binds → effectively maximizes forward progress.
    Q_V  =   0.5  # progress weight (positive — W must be PSD)
    R_A  =   0.1  # acceleration
    R_D  =   0.2  # steering rate (higher → smoother steering, less oscillation)

    Q_C_E = 400.0  # terminal contouring weight (4× stage to strongly close error)
    Q_L_E =  80.0  # terminal lag weight

    ocp = AcadosOcp()
    ocp.model  = model
    ocp.dims.N = N

    # Stage cost: y = [e_c, e_l, v_theta, a, delta_dot]
    ocp.cost.cost_type   = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"

    ny   = 5  # [e_c, e_l, v_theta, a, delta_dot]
    ny_e = 2  # [e_c, e_l]

    # Weight matrix W  (diagonal, must be positive semi-definite)
    ocp.cost.W   = np.diag([Q_C, Q_L, Q_V, R_A, R_D])
    ocp.cost.W_e = np.diag([Q_C_E, Q_L_E])

    # yref[2] = V_THETA_REF >> v_max so the constraint always binds and the
    # solver drives v_theta to its maximum allowed value every step.
    V_THETA_REF = 12.0  # [m/s]  2× ERP-42 v_max — intentionally unreachable
    ocp.cost.yref   = np.array([0.0, 0.0, V_THETA_REF, 0.0, 0.0])
    ocp.cost.yref_e = np.array([0.0, 0.0])

    ocp.cost.Vx   = np.zeros((ny, NX))
    ocp.cost.Vu   = np.zeros((ny, NU))
    ocp.cost.Vx_e = np.zeros((ny_e, NX))

    # Map model.cost_y_expr → ocp cost residuals
    # [e_c, e_l, v_theta, a, delta_dot] — set Vx/Vu accordingly
    # (acados uses nonlinear LS: cost = ||y_expr - yref||^2_W)
    # We leave Vx/Vu as zeros since cost_y_expr is used directly.

    # Constraints — ERP-42 physical limits
    # State bounds: [X, Y, phi, v, delta, theta]
    #   v_max     = 5.5 m/s  (ERP-42)
    #   delta_max = 0.349 rad = 20 deg  (ERP-42)
    ocp.constraints.lbx   = np.array([-1e6, -1e6, -1e6, 0.0, -0.349, 0.0])
    ocp.constraints.ubx   = np.array([ 1e6,  1e6,  1e6, 5.5,  0.349, 1e6])
    ocp.constraints.idxbx = np.array([0, 1, 2, 3, 4, 5])

    # Input bounds: [a, delta_dot, v_theta]
    #   a:         [-3.0, 2.0] m/s²
    #   delta_dot: ±0.3 rad/s
    #   v_theta:   [0, 11.0] m/s  (2× v_max — room for progress maximization)
    ocp.constraints.lbu   = np.array([-3.0, -0.3, 0.0])
    ocp.constraints.ubu   = np.array([ 2.0,  0.3, 11.0])
    ocp.constraints.idxbu = np.array([0, 1, 2])

    # Initial state constraint (set at runtime)
    ocp.constraints.x0 = np.zeros(NX)

    # Online parameters (path reference per stage)
    ocp.parameter_values = np.zeros(NP)

    # Solver options
    ocp.solver_options.qp_solver          = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx     = "GAUSS_NEWTON"
    ocp.solver_options.integrator_type    = "ERK"
    ocp.solver_options.nlp_solver_type    = "SQP_RTI"  # real-time iteration
    ocp.solver_options.sim_method_num_stages  = 4  # RK4
    ocp.solver_options.sim_method_num_steps   = 1
    ocp.solver_options.tf                 = N * dt
    ocp.solver_options.print_level        = 0

    # Code generation settings
    ocp.code_export_directory = OUTPUT_DIR

    return ocp


def main():
    print("=== MPCC acados Solver Code Generation ===")
    print(f"Output directory: {OUTPUT_DIR}")

    model = create_model()
    ocp   = create_ocp(model)

    json_file = os.path.join(OUTPUT_DIR, "mpcc_ocp.json")

    # Update deprecated API for newer acados versions
    ocp.code_gen_opts.code_export_directory = OUTPUT_DIR

    # Generate C code only (do not build shared lib — CMake handles that)
    try:
        ocp.generate_external_functions()
        ocp.dump_to_json(json_file)
        from acados_template.acados_ocp import render_acados_templates
        render_acados_templates(json_file)
        print("\nCode generation via render_acados_templates complete.")
    except Exception:
        # Fallback: use AcadosOcpSolver(generate=True, build=False) and ignore load error
        try:
            AcadosOcpSolver(ocp, json_file=json_file, generate=True, build=False)
        except OSError:
            pass  # Expected: shared lib not yet built
        print("\nCode generation complete (fallback path).")

    print("\nGenerated files:")
    for entry in sorted(os.listdir(OUTPUT_DIR)):
        print(f"  {entry}")
    print("\nTo build the solver library via CMake:")
    print(f"  cmake -B build && cmake --build build")


if __name__ == "__main__":
    main()
