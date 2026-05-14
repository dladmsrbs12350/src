#pragma once
#include <Eigen/Dense>
#include <array>
#include <vector>

namespace mpcc {

// ── State ──────────────────────────────────────────────────────────────────
// x = [X, Y, phi, v, delta, theta]
struct VehicleState {
    double X     = 0.0;  // position x [m]
    double Y     = 0.0;  // position y [m]
    double phi   = 0.0;  // heading angle [rad]
    double v     = 0.0;  // speed [m/s]
    double delta = 0.0;  // steering angle [rad]
    double theta = 0.0;  // path progress (arc length) [m]

    Eigen::Matrix<double, 6, 1> toVector() const {
        return (Eigen::Matrix<double, 6, 1>() << X, Y, phi, v, delta, theta).finished();
    }

    static VehicleState fromVector(const Eigen::Matrix<double, 6, 1>& v_) {
        return {v_(0), v_(1), v_(2), v_(3), v_(4), v_(5)};
    }
};

// ── Input ──────────────────────────────────────────────────────────────────
// u = [a, delta_dot, v_theta]
struct VehicleInput {
    double a          = 0.0;  // acceleration [m/s²]
    double delta_dot  = 0.0;  // steering rate [rad/s]
    double v_theta    = 0.0;  // path progress rate [m/s]

    Eigen::Matrix<double, 3, 1> toVector() const {
        return (Eigen::Matrix<double, 3, 1>() << a, delta_dot, v_theta).finished();
    }
};

// ── Vehicle physical parameters ────────────────────────────────────────────
// Defaults match ERP-42 racing vehicle and the acados OCP model (generate_solver.py).
// Keeping these in sync avoids warm-start dynamics mismatch in simulateStep().
struct VehicleParams {
    double l_f      = 0.606;  // front half-wheelbase [m]  — ERP-42 (1.212 m / 2)
    double l_r      = 0.606;  // rear  half-wheelbase [m]
    double v_max    = 5.5;    // [m/s]
    double v_min    = 0.0;
    double a_max    = 2.0;    // [m/s²]
    double a_min    = -3.0;
    double delta_max     = 0.349;  // [rad]  ≈ 20 deg
    double delta_dot_max = 0.3;    // [rad/s]
    double v_theta_max   = 11.0;   // max path progress rate [m/s]

    double wheelbase() const { return l_f + l_r; }
};

// ── MPCC cost / solver parameters ─────────────────────────────────────────
struct MpccParams {
    int    N  = 20;     // horizon steps
    double dt = 0.05;   // sampling time [s]

    // Stage cost weights
    double q_contouring = 50.0;    // lateral error
    double q_lag        = 10.0;    // longitudinal error
    double q_progress   = 0.5;     // progress reward

    // Input regularization
    double r_accel       = 0.1;
    double r_steer_rate  = 0.1;
    double r_path_speed  = 0.01;

    // Rate-of-change smoothness penalties
    double r_delta_accel = 0.5;
    double r_delta_steer = 0.5;
};

// ── Reference at a path point ──────────────────────────────────────────────
struct PathReference {
    double X_ref   = 0.0;
    double Y_ref   = 0.0;
    double psi_ref = 0.0;  // tangent heading [rad]
    double kappa   = 0.0;  // curvature [1/m]
};

// ── Solver output ──────────────────────────────────────────────────────────
struct MpccSolverOutput {
    VehicleInput    u0;                          // first optimal input to apply
    std::vector<VehicleState> predicted_states;  // N+1 states
    std::vector<VehicleInput> predicted_inputs;  // N inputs
    double contouring_error = 0.0;               // current e_c [m]
    double lag_error        = 0.0;               // current e_l [m]
    double solve_time_ms    = 0.0;
    int    solver_status    = 0;                 // 0 = success
};

}  // namespace mpcc
