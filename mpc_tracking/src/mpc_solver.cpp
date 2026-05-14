#include "mpc_tracking/mpc_solver.hpp"

#include <cppad/cppad.hpp>
#include <cppad/ipopt/solve.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace mpc_tracking
{

namespace
{

// ---------------------------------------------------------------------------
// Variable index layout
//
// States  (N per variable): x, y, psi, v, delta_a, s
// Controls (N-1 per var):   delta_cmd, v_target, v_s
//
// Total vars        = 6*N + 3*(N-1) = 9N - 3
// Total constraints = 6*N
// ---------------------------------------------------------------------------
struct Index
{
  std::size_t x;
  std::size_t y;
  std::size_t psi;
  std::size_t v;
  std::size_t delta_a;
  std::size_t s;           // virtual arc-length progress
  std::size_t delta_cmd;   // N-1 entries
  std::size_t v_target;    // N-1 entries
  std::size_t v_s;         // N-1 entries  (virtual path speed)

  explicit Index(std::size_t N)
  : x(0),
    y(N),
    psi(2 * N),
    v(3 * N),
    delta_a(4 * N),
    s(5 * N),
    delta_cmd(6 * N),
    v_target(6 * N + (N - 1)),
    v_s(6 * N + 2 * (N - 1))
  {}
};

using ADd = CppAD::AD<double>;

// Evaluate a polynomial and its first derivative at x0 using Horner's scheme.
// Works on both double and CppAD::AD<double>.
inline void poly_value_and_slope(
  const Eigen::VectorXd & coeffs, const ADd & x0, ADd & f, ADd & dfdx)
{
  f    = (coeffs.size() > 0) ? ADd(coeffs[0]) : ADd(0.0);
  dfdx = ADd(0.0);
  ADd xp = 1.0;
  for (Eigen::Index i = 1; i < coeffs.size(); ++i) {
    dfdx += static_cast<double>(i) * coeffs[i] * xp;
    xp   *= x0;
    f    += coeffs[i] * xp;
  }
}

// ---------------------------------------------------------------------------
// MPCC cost + dynamics functor
//
// Cost:
//   Σ_t  [ w_ec * e_c(t)^2  +  w_el * e_l(t)^2 ]
//   Σ_{t<N-1} [ w_delta * δ_cmd^2
//               + w_vtarget * (v_tgt - ref_v)^2
//               + w_v * (v - v_s)^2
//               - w_progress * v_s            ]      ← maximise progress
//   Σ_{t<N-2} [ w_delta_change * Δδ_cmd^2
//               + w_vtarget_change * Δv_tgt^2
//               + w_vs_change * Δv_s^2        ]
//
// Contouring error (perpendicular to path):
//   e_c = ( -f'(s) * (x - s)  +  (y - f(s)) ) / sqrt(1 + f'(s)^2)
//
// Lag error (along path):
//   e_l = (  (x - s)  +  f'(s) * (y - f(s)) ) / sqrt(1 + f'(s)^2)
//
// Dynamics (kinematic bicycle + first-order steering lag + virtual progress):
//   x_{t+1}       = x_t       + v_t * cos(ψ_t) * dt
//   y_{t+1}       = y_t       + v_t * sin(ψ_t) * dt
//   ψ_{t+1}       = ψ_t       - v_t / Lf * δ_a_t * dt
//   v_{t+1}       = v_t       + k_v * (v_tgt_t - v_t) * dt
//   δ_a_{t+1}     = δ_a_t     + (δ_cmd_t - δ_a_t) * α
//   s_{t+1}       = s_t       + v_s_t * dt
// ---------------------------------------------------------------------------
class FgEval
{
public:
  using ADvector = CPPAD_TESTVECTOR(ADd);

  FgEval(const SolverParams & p, double effective_ref_v,
         const Eigen::VectorXd & coeffs, const Index & idx)
  : p_(p), ref_v_eff_(effective_ref_v), coeffs_(coeffs), i_(idx)
  {}

  void operator()(ADvector & fg, const ADvector & vars)
  {
    const auto N = static_cast<int>(p_.horizon);
    fg[0] = 0;

    // ── Stage costs: contouring and lag errors (all N steps) ─────────────
    for (int t = 0; t < N; ++t) {
      const ADd x_t = vars[i_.x + t];
      const ADd y_t = vars[i_.y + t];
      const ADd s_t = vars[i_.s + t];

      ADd f_s, dfdx_s;
      poly_value_and_slope(coeffs_, s_t, f_s, dfdx_s);

      // Normalise by sqrt(1 + slope^2) so errors are in metres regardless
      // of path curvature. The argument is always ≥ 1, so no division hazard.
      const ADd norm = CppAD::sqrt(1.0 + dfdx_s * dfdx_s);
      const ADd dx   = x_t - s_t;
      const ADd dy   = y_t - f_s;

      const ADd e_c = (-dfdx_s * dx + dy) / norm;   // contouring (⊥)
      const ADd e_l = (dx + dfdx_s * dy) / norm;    // lag        (∥)

      fg[0] += p_.w_ec * CppAD::pow(e_c, 2);
      fg[0] += p_.w_el * CppAD::pow(e_l, 2);
    }

    // ── Control costs (N-1 steps) ─────────────────────────────────────────
    for (int t = 0; t < N - 1; ++t) {
      const ADd delta_cmd_t = vars[i_.delta_cmd + t];
      const ADd v_target_t  = vars[i_.v_target  + t];
      const ADd v_s_t       = vars[i_.v_s       + t];
      const ADd v_t         = vars[i_.v         + t];

      fg[0] += p_.w_delta   * CppAD::pow(delta_cmd_t, 2);
      fg[0] += p_.w_vtarget * CppAD::pow(v_target_t - ref_v_eff_, 2);
      // Speed coupling: keep vehicle speed tracking virtual progress speed.
      fg[0] += p_.w_v       * CppAD::pow(v_t - v_s_t, 2);
      // Progress reward: subtract so IPOPT (minimiser) drives v_s upward.
      // w_el * e_l^2 and w_v * (v - v_s)^2 bound the optimal v_s from above.
      fg[0] -= p_.w_progress * v_s_t;
    }

    // ── Rate-of-change smoothness (N-2 steps) ────────────────────────────
    for (int t = 0; t < N - 2; ++t) {
      fg[0] += p_.w_delta_change *
               CppAD::pow(vars[i_.delta_cmd + t + 1] - vars[i_.delta_cmd + t], 2);
      fg[0] += p_.w_vtarget_change *
               CppAD::pow(vars[i_.v_target + t + 1] - vars[i_.v_target + t], 2);
      fg[0] += p_.w_vs_change *
               CppAD::pow(vars[i_.v_s + t + 1] - vars[i_.v_s + t], 2);
    }

    // ── Initial state constraints (pinned via tight bounds in solve()) ────
    fg[1 + i_.x]       = vars[i_.x];
    fg[1 + i_.y]       = vars[i_.y];
    fg[1 + i_.psi]     = vars[i_.psi];
    fg[1 + i_.v]       = vars[i_.v];
    fg[1 + i_.delta_a] = vars[i_.delta_a];
    fg[1 + i_.s]       = vars[i_.s];

    const double dt    = p_.dt;
    const double Lf    = p_.wheelbase;
    const double k_v   = p_.k_v;
    const double alpha = (p_.steer_tau <= dt) ? 1.0 : (dt / p_.steer_tau);

    // ── Dynamics constraints ──────────────────────────────────────────────
    for (int t = 1; t < N; ++t) {
      const ADd x1       = vars[i_.x       + t];
      const ADd y1       = vars[i_.y       + t];
      const ADd psi1     = vars[i_.psi     + t];
      const ADd v1       = vars[i_.v       + t];
      const ADd delta_a1 = vars[i_.delta_a + t];
      const ADd s1       = vars[i_.s       + t];

      const ADd x0       = vars[i_.x       + t - 1];
      const ADd y0       = vars[i_.y       + t - 1];
      const ADd psi0     = vars[i_.psi     + t - 1];
      const ADd v0       = vars[i_.v       + t - 1];
      const ADd delta_a0 = vars[i_.delta_a + t - 1];
      const ADd s0       = vars[i_.s       + t - 1];

      const ADd delta_c0 = vars[i_.delta_cmd + t - 1];
      const ADd vtgt0    = vars[i_.v_target  + t - 1];
      const ADd vs0      = vars[i_.v_s       + t - 1];

      // Kinematic bicycle (psi uses delta_actual, not delta_cmd).
      fg[1 + i_.x       + t] = x1       - (x0       + v0 * CppAD::cos(psi0) * dt);
      fg[1 + i_.y       + t] = y1       - (y0       + v0 * CppAD::sin(psi0) * dt);
      fg[1 + i_.psi     + t] = psi1     - (psi0     - v0 / Lf * delta_a0 * dt);
      fg[1 + i_.v       + t] = v1       - (v0       + k_v * (vtgt0 - v0) * dt);
      // First-order steering actuator lag.
      fg[1 + i_.delta_a + t] = delta_a1 - (delta_a0 + (delta_c0 - delta_a0) * alpha);
      // Virtual arc-length progress dynamics.
      fg[1 + i_.s       + t] = s1       - (s0       + vs0 * dt);
    }
  }

private:
  SolverParams    p_;
  double          ref_v_eff_;
  Eigen::VectorXd coeffs_;
  Index           i_;
};

}  // namespace

// ---------------------------------------------------------------------------
MpcSolver::MpcSolver(const SolverParams & params)
: p_(params)
{}

void MpcSolver::set_params(const SolverParams & params)
{
  if (params.horizon != p_.horizon) {
    has_warm_start_ = false;
    warm_vars_.clear();
  }
  p_ = params;
}

// ---------------------------------------------------------------------------
// predict_n_steps – propagate MPCC state forward without AD
// ---------------------------------------------------------------------------
Eigen::VectorXd MpcSolver::predict_n_steps(
  double v_actual,
  double delta_actual,
  double delta_cmd_last,
  double s_in,
  double v_s_last,
  double v_target,
  int    n_steps) const
{
  if (n_steps < 1) n_steps = 1;

  const double dt    = p_.dt;
  const double Lf    = p_.wheelbase;
  const double alpha = (p_.steer_tau <= dt) ? 1.0 : (dt / p_.steer_tau);
  const double k_v   = p_.k_v;

  double x = 0.0, y = 0.0, psi = 0.0;
  double v       = v_actual;
  double delta_a = delta_actual;
  double s       = s_in;

  for (int i = 0; i < n_steps; ++i) {
    const double x_new       = x       + v * std::cos(psi) * dt;
    const double y_new       = y       + v * std::sin(psi) * dt;
    const double psi_new     = psi     - v / Lf * delta_a * dt;
    const double v_new       = v       + k_v * (v_target - v) * dt;
    const double delta_a_new = delta_a + (delta_cmd_last - delta_a) * alpha;
    const double s_new       = s       + v_s_last * dt;

    x = x_new;  y = y_new;  psi = psi_new;
    v = v_new;  delta_a = delta_a_new;  s = s_new;
  }

  Eigen::VectorXd st(kStateSize);
  st << x, y, psi, v, delta_a, s;
  return st;
}

Eigen::VectorXd MpcSolver::predict_one_step(
  double v_actual,
  double delta_actual,
  double delta_cmd_last,
  double s_in,
  double v_s_last,
  double v_target) const
{
  return predict_n_steps(v_actual, delta_actual, delta_cmd_last,
                         s_in, v_s_last, v_target, 1);
}

void MpcSolver::reset_warm_start()
{
  has_warm_start_ = false;
  warm_vars_.clear();
}

// ---------------------------------------------------------------------------
// solve
// ---------------------------------------------------------------------------
SolverResult MpcSolver::solve(
  const Eigen::VectorXd & state,
  const Eigen::VectorXd & coeffs,
  const SolveOverrides  & ov) const
{
  using Dvector = CPPAD_TESTVECTOR(double);

  SolverResult out;
  const std::size_t N = p_.horizon;

  if (N < 3 || coeffs.size() < 2 || state.size() < kStateSize) {
    return out;
  }

  const Index idx(N);

  const double x       = state[0];
  const double y       = state[1];
  const double psi     = state[2];
  const double v       = state[3];
  const double delta_a = state[4];
  const double s       = state[5];

  const double ref_v_eff = ov.has_ref_v
    ? std::clamp(ov.ref_v,      p_.speed_min, p_.speed_max) : p_.ref_v;
  const double speed_max_eff = ov.has_speed_max
    ? std::clamp(ov.speed_max,  p_.speed_min, p_.speed_max) : p_.speed_max;

  const std::size_t n_state       = static_cast<std::size_t>(kStateSize);
  const std::size_t n_vars        = n_state * N + (N - 1) * 3;   // 9N - 3
  const std::size_t n_constraints = n_state * N;                  // 6N

  // --- Initialise decision variables ------------------------------------
  Dvector vars(n_vars);
  for (std::size_t i = 0; i < n_vars; ++i) vars[i] = 0.0;

  vars[idx.x]       = x;
  vars[idx.y]       = y;
  vars[idx.psi]     = psi;
  vars[idx.v]       = v;
  vars[idx.delta_a] = delta_a;
  vars[idx.s]       = s;

  // Seed s trajectory with linear extrapolation from current speed.
  for (std::size_t t = 1; t < N; ++t) {
    vars[idx.s + t] = std::min(s + v * static_cast<double>(t) * p_.dt, p_.s_max);
  }
  // Seed v_s with current speed as a neutral starting point.
  for (std::size_t t = 0; t < N - 1; ++t) {
    vars[idx.v_s + t] = std::clamp(v, 0.0, speed_max_eff);
  }

  // Warm start: shift previous decision variables by one step.
  if (has_warm_start_ && warm_vars_.size() == 3 * (N - 1)) {
    for (std::size_t t = 0; t < N - 1; ++t) {
      const std::size_t src = std::min(t + 1, N - 2);
      vars[idx.delta_cmd + t] = std::clamp(warm_vars_[src],
                                            p_.steer_min,  p_.steer_max);
      vars[idx.v_target  + t] = std::clamp(warm_vars_[(N - 1) + src],
                                            p_.speed_min,  speed_max_eff);
      vars[idx.v_s       + t] = std::clamp(warm_vars_[2 * (N - 1) + src],
                                            0.0,           speed_max_eff);
    }
  }

  // --- Variable bounds --------------------------------------------------
  Dvector vars_lb(n_vars), vars_ub(n_vars);

  // State variables: free, except s which must stay inside the polynomial.
  for (std::size_t i = 0; i < idx.delta_cmd; ++i) {
    vars_lb[i] = -1.0e19;
    vars_ub[i] =  1.0e19;
  }
  for (std::size_t t = 0; t < N; ++t) {
    vars_lb[idx.s + t] = 0.0;
    vars_ub[idx.s + t] = p_.s_max;
  }

  // delta_cmd: hardware steering limits.
  for (std::size_t i = idx.delta_cmd; i < idx.v_target; ++i) {
    vars_lb[i] = p_.steer_min;
    vars_ub[i] = p_.steer_max;
  }
  // v_target: speed actuator limits.
  for (std::size_t i = idx.v_target; i < idx.v_s; ++i) {
    vars_lb[i] = p_.speed_min;
    vars_ub[i] = speed_max_eff;
  }
  // v_s: virtual progress speed (never negative – no reversing along path).
  for (std::size_t i = idx.v_s; i < n_vars; ++i) {
    vars_lb[i] = 0.0;
    vars_ub[i] = speed_max_eff;
  }

  // --- Constraint bounds (equalities = 0, initial state pinned) ---------
  Dvector con_lb(n_constraints), con_ub(n_constraints);
  for (std::size_t i = 0; i < n_constraints; ++i) {
    con_lb[i] = 0.0;
    con_ub[i] = 0.0;
  }
  con_lb[idx.x]       = con_ub[idx.x]       = x;
  con_lb[idx.y]       = con_ub[idx.y]       = y;
  con_lb[idx.psi]     = con_ub[idx.psi]     = psi;
  con_lb[idx.v]       = con_ub[idx.v]       = v;
  con_lb[idx.delta_a] = con_ub[idx.delta_a] = delta_a;
  con_lb[idx.s]       = con_ub[idx.s]       = s;

  // --- IPOPT options ----------------------------------------------------
  std::string options;
  options += "Integer print_level  0\n";
  options += "Sparse  true        forward\n";
  options += "Sparse  true        reverse\n";
  options += "Numeric max_cpu_time  " + std::to_string(p_.max_cpu_time) + "\n";

  FgEval fg_eval(p_, ref_v_eff, coeffs, idx);

  CppAD::ipopt::solve_result<Dvector> sol;
  CppAD::ipopt::solve<Dvector, FgEval>(
    options, vars, vars_lb, vars_ub, con_lb, con_ub, fg_eval, sol);

  out.ok   = (sol.status == CppAD::ipopt::solve_result<Dvector>::success);
  out.cost = sol.obj_value;

  out.steering      = sol.x[idx.delta_cmd];
  out.target_speed  = sol.x[idx.v_target];
  out.virtual_speed = sol.x[idx.v_s];

  out.pred_x.reserve(N);
  out.pred_y.reserve(N);
  out.pred_delta_actual.reserve(N);
  out.pred_s.reserve(N);
  for (std::size_t t = 0; t < N; ++t) {
    out.pred_x.push_back(sol.x[idx.x       + t]);
    out.pred_y.push_back(sol.x[idx.y       + t]);
    out.pred_delta_actual.push_back(sol.x[idx.delta_a + t]);
    out.pred_s.push_back(sol.x[idx.s       + t]);
  }

  // Cache decision vars for next warm start (skip on failure).
  if (out.ok) {
    warm_vars_.resize(3 * (N - 1));
    for (std::size_t t = 0; t < N - 1; ++t) {
      warm_vars_[t]             = sol.x[idx.delta_cmd + t];
      warm_vars_[(N - 1) + t]   = sol.x[idx.v_target  + t];
      warm_vars_[2 * (N - 1) + t] = sol.x[idx.v_s     + t];
    }
    has_warm_start_ = true;
  }

  return out;
}

}  // namespace mpc_tracking
