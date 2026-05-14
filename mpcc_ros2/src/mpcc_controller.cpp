#include "mpcc_ros2/mpcc_controller.hpp"
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <iostream>

// Include acados generated headers when available.
// The build system adds the generated/ directory to include paths.
#ifdef MPCC_ACADOS_GENERATED
  #include "acados_solver_mpcc.h"
  #include "acados/utils/print.h"
  #include "acados_c/ocp_nlp_interface.h"
#endif

namespace mpcc {

// ── Constructor / Destructor ───────────────────────────────────────────────

MpccController::MpccController(const MpccParams& mpcc_params,
                               const VehicleParams& veh_params)
    : mpcc_params_(mpcc_params), veh_params_(veh_params)
{
    const int N = mpcc_params_.N;
    warm_inputs_.resize(N, VehicleInput{});
    warm_states_.resize(N + 1, VehicleState{});

#ifdef MPCC_ACADOS_GENERATED
    initSolver();
#endif
}

MpccController::~MpccController() {
#ifdef MPCC_ACADOS_GENERATED
    if (capsule_) {
        mpcc_acados_free(capsule_);
        mpcc_acados_free_capsule(capsule_);
    }
#endif
}

// ── Solver init (acados) ───────────────────────────────────────────────────

void MpccController::initSolver() {
#ifdef MPCC_ACADOS_GENERATED
    capsule_ = mpcc_acados_create_capsule();
    int status = mpcc_acados_create(capsule_);
    if (status != 0)
        throw std::runtime_error("MpccController: acados solver creation failed: "
                                 + std::to_string(status));
#endif
}

// ── setPath ────────────────────────────────────────────────────────────────

void MpccController::setPath(std::shared_ptr<PathHandler> path) {
    path_     = path;
    theta_est_ = 0.0;
    // Reset warm start
    std::fill(warm_inputs_.begin(), warm_inputs_.end(), VehicleInput{});
}

// ── Simulate one step (kinematic bicycle RK4) ─────────────────────────────

VehicleState MpccController::simulateStep(const VehicleState& x,
                                           const VehicleInput& u) const {
    const double dt = mpcc_params_.dt;
    const double lr = veh_params_.l_r;
    const double lf = veh_params_.l_f;

    auto f = [&](const VehicleState& s) -> VehicleState {
        double beta = std::atan2(lr * std::tan(s.delta), lf + lr);
        VehicleState ds;
        ds.X     = s.v * std::cos(s.phi + beta);
        ds.Y     = s.v * std::sin(s.phi + beta);
        ds.phi   = s.v / lr * std::sin(beta);
        ds.v     = u.a;
        ds.delta = u.delta_dot;
        ds.theta = u.v_theta;
        return ds;
    };

    auto add = [](const VehicleState& a, const VehicleState& b, double h) {
        VehicleState r;
        r.X = a.X + h * b.X; r.Y = a.Y + h * b.Y;
        r.phi = a.phi + h * b.phi; r.v = a.v + h * b.v;
        r.delta = a.delta + h * b.delta; r.theta = a.theta + h * b.theta;
        return r;
    };

    VehicleState k1 = f(x);
    VehicleState k2 = f(add(x, k1, dt / 2.0));
    VehicleState k3 = f(add(x, k2, dt / 2.0));
    VehicleState k4 = f(add(x, k3, dt));

    VehicleState xn;
    xn.X     = x.X     + (dt / 6.0) * (k1.X + 2*k2.X + 2*k3.X + k4.X);
    xn.Y     = x.Y     + (dt / 6.0) * (k1.Y + 2*k2.Y + 2*k3.Y + k4.Y);
    xn.phi   = x.phi   + (dt / 6.0) * (k1.phi + 2*k2.phi + 2*k3.phi + k4.phi);
    xn.v     = x.v     + (dt / 6.0) * (k1.v + 2*k2.v + 2*k3.v + k4.v);
    xn.delta = x.delta + (dt / 6.0) * (k1.delta + 2*k2.delta + 2*k3.delta + k4.delta);
    xn.theta = x.theta + (dt / 6.0) * (k1.theta + 2*k2.theta + 2*k3.theta + k4.theta);
    return xn;
}

// ── updateReference ───────────────────────────────────────────────────────

void MpccController::updateReference(const VehicleState& state) {
#ifdef MPCC_ACADOS_GENERATED
    if (!path_ || !capsule_) return;
    const int N = mpcc_params_.N;
    const double dt = mpcc_params_.dt;
    const double L  = path_->totalLength();

    // Walk theta forward along the warm-start trajectory.
    // Wrap modulo path length so circular tracks don't get stuck at the endpoint.
    double theta = (L > 1e-9) ? std::fmod(theta_est_, L) : theta_est_;

    for (int k = 0; k <= N; ++k) {
        if (L > 1e-9) {
            theta = std::fmod(theta, L);
            if (theta < 0.0) theta += L;
        } else {
            theta = std::clamp(theta, 0.0, L);
        }

        PathReference ref = path_->reference(theta);
        double p[3] = {ref.X_ref, ref.Y_ref, ref.psi_ref};
        mpcc_acados_update_params(capsule_, k, p, 3);

        if (k < N) {
            double v_theta_warm = (k < static_cast<int>(warm_inputs_.size()))
                                   ? warm_inputs_[k].v_theta : 1.0;
            theta += v_theta_warm * dt;
        }
    }
#endif
}

// ── shiftWarmStart ────────────────────────────────────────────────────────

void MpccController::shiftWarmStart() {
    const int N = mpcc_params_.N;
    // Shift inputs: [u1, u2, ..., u_{N-1}, u_{N-1}]
    for (int k = 0; k < N - 1; ++k)
        warm_inputs_[k] = warm_inputs_[k + 1];
    // Shift states
    for (int k = 0; k < N; ++k)
        warm_states_[k] = warm_states_[k + 1];
    // Extrapolate last state
    if (N >= 1) {
        warm_states_[N] = simulateStep(warm_states_[N - 1], warm_inputs_[N - 1]);
    }
}

// ── solve ─────────────────────────────────────────────────────────────────

MpccSolverOutput MpccController::solve(const VehicleState& state) {
    MpccSolverOutput out;
    auto t_start = std::chrono::high_resolution_clock::now();

    if (!hasPath()) {
        out.solver_status = -1;
        return out;
    }

    // Update theta estimate from vehicle position.
    // Wrap theta_est_ so it stays in [0, L) for circular/closed paths,
    // ensuring updateReference walks the correct section of the path.
    {
        double L = path_->totalLength();
        if (L > 1e-9 && theta_est_ > L)
            theta_est_ = std::fmod(theta_est_, L);
    }
    Eigen::Vector2d pos(state.X, state.Y);
    theta_est_ = path_->project(pos, theta_est_);

    const int N = mpcc_params_.N;

#ifdef MPCC_ACADOS_GENERATED
    if (!capsule_) {
        initSolver();
    }

    // Update path reference parameters
    updateReference(state);

    // Get acados NLP pointers
    ocp_nlp_config* nlp_config = mpcc_acados_get_nlp_config(capsule_);
    ocp_nlp_dims*   nlp_dims   = mpcc_acados_get_nlp_dims(capsule_);
    ocp_nlp_in*     nlp_in     = mpcc_acados_get_nlp_in(capsule_);
    ocp_nlp_out*    nlp_out    = mpcc_acados_get_nlp_out(capsule_);

    // Set initial state constraint
    double x0[6] = {state.X, state.Y, state.phi, state.v, state.delta, state.theta};
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "lbx", x0);
    ocp_nlp_constraints_model_set(nlp_config, nlp_dims, nlp_in, nlp_out, 0, "ubx", x0);

    // Apply warm start
    for (int k = 0; k < N; ++k) {
        double x_k[6] = {warm_states_[k].X, warm_states_[k].Y, warm_states_[k].phi,
                         warm_states_[k].v, warm_states_[k].delta, warm_states_[k].theta};
        double u_k[3] = {warm_inputs_[k].a, warm_inputs_[k].delta_dot, warm_inputs_[k].v_theta};
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "x", x_k);
        ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, k, "u", u_k);
    }
    double x_N[6] = {warm_states_[N].X, warm_states_[N].Y, warm_states_[N].phi,
                     warm_states_[N].v, warm_states_[N].delta, warm_states_[N].theta};
    ocp_nlp_out_set(nlp_config, nlp_dims, nlp_out, nlp_in, N, "x", x_N);

    // Solve
    out.solver_status = mpcc_acados_solve(capsule_);

    // Extract solution
    double u_opt[3];
    ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, 0, "u", u_opt);
    out.u0.a         = u_opt[0];
    out.u0.delta_dot = u_opt[1];
    out.u0.v_theta   = u_opt[2];

    out.predicted_inputs.resize(N);
    out.predicted_states.resize(N + 1);
    for (int k = 0; k < N; ++k) {
        double xk[6], uk[3];
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "x", xk);
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, k, "u", uk);
        out.predicted_states[k] = VehicleState{xk[0], xk[1], xk[2], xk[3], xk[4], xk[5]};
        out.predicted_inputs[k] = VehicleInput{uk[0], uk[1], uk[2]};
        warm_inputs_[k] = out.predicted_inputs[k];
        warm_states_[k] = out.predicted_states[k];
    }
    {
        double xN[6];
        ocp_nlp_out_get(nlp_config, nlp_dims, nlp_out, N, "x", xN);
        out.predicted_states[N] = VehicleState{xN[0], xN[1], xN[2], xN[3], xN[4], xN[5]};
        warm_states_[N] = out.predicted_states[N];
    }

#else
    // ── Fallback: dummy output when acados not compiled in ────────────────
    // Useful for standalone path_handler tests without acados.
    out.u0 = VehicleInput{0.0, 0.0, 1.0};
    out.predicted_inputs.resize(N, out.u0);
    out.predicted_states.resize(N + 1, state);
    VehicleState cur = state;
    for (int k = 0; k <= N; ++k) {
        out.predicted_states[k] = cur;
        if (k < N) cur = simulateStep(cur, out.u0);
    }
    out.solver_status = 0;
#endif

    // Compute errors using theta_est_ as the projection hint.
    // state.theta is the OCP's internal progress variable and can grow large
    // (> path length) over time; theta_est_ is maintained via actual projection
    // and always points to the current position on the path.
    {
        VehicleState s2 = state;
        s2.theta = theta_est_;
        path_->computeErrors(s2, out.contouring_error, out.lag_error);
    }

    auto t_end = std::chrono::high_resolution_clock::now();
    out.solve_time_ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

    return out;
}

}  // namespace mpcc
