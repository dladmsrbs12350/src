#pragma once

#include <Eigen/Dense>

#include <cstddef>
#include <vector>

namespace mpc_tracking
{

// ---------------------------------------------------------------------------
// Solver parameters (MPCC formulation)
// ---------------------------------------------------------------------------
struct SolverParams
{
  std::size_t horizon     = 25;
  double dt               = 0.02;
  double wheelbase        = 1.04;
  double k_v              = 0.4;
  double ref_v            = 1.0;
  double steer_tau        = 0.15;
  double steer_min        = -0.3491;
  double steer_max        =  0.3491;
  double speed_min        = 0.0;
  double speed_max        = 5.5;
  double max_cpu_time     = 0.05;
  // Maximum arc-length progress the solver is allowed to look ahead.
  // Should match controller.max_polyfit_distance so s stays inside the
  // valid polynomial domain.
  double s_max            = 8.0;

  // MPCC cost weights ---------------------------------------------------
  // Contouring error e_c (perpendicular distance to path reference)
  double w_ec             = 500.0;
  // Lag error e_l (along-path distance to path reference)
  double w_el             = 100.0;
  // Speed coupling: penalise |v - v_s| so virtual speed tracks real speed
  double w_v              = 1.0;
  // Steering command magnitude
  double w_delta          = 100.0;
  // Progress maximisation: subtract w_progress * v_s from cost
  double w_progress       = 0.1;
  // v_target deviation from ref_v
  double w_vtarget        = 100.0;
  // Rate-of-change smoothness
  double w_delta_change   = 1000.0;
  double w_vtarget_change = 1.0;
  double w_vs_change      = 10.0;
};

// ---------------------------------------------------------------------------
// Per-solve overrides (used for curvature-based speed cap)
// ---------------------------------------------------------------------------
struct SolveOverrides
{
  bool   has_ref_v    = false;
  double ref_v        = 0.0;
  bool   has_speed_max = false;
  double speed_max    = 0.0;
};

// ---------------------------------------------------------------------------
// Solver output
// ---------------------------------------------------------------------------
struct SolverResult
{
  bool   ok            = false;
  double cost          = 0.0;
  double steering      = 0.0;       // delta_cmd[0]
  double target_speed  = 0.0;       // v_target[0]
  double virtual_speed = 0.0;       // v_s[0]: virtual path-progress speed
  std::vector<double> pred_x;
  std::vector<double> pred_y;
  std::vector<double> pred_delta_actual;
  std::vector<double> pred_s;       // predicted progress along polynomial
};

// ---------------------------------------------------------------------------
// MpcSolver – MPCC variant
//
// State vector (kStateSize = 6): [x, y, psi, v, delta_a, s]
//   s  = virtual arc-length progress along the reference polynomial
//
// Control inputs (per step): [delta_cmd, v_target, v_s]
//   v_s = virtual speed along path (drives s dynamics, maximised in cost)
// ---------------------------------------------------------------------------
class MpcSolver
{
public:
  // x, y, psi, v, delta_a, s
  static constexpr int kStateSize = 6;

  explicit MpcSolver(const SolverParams & params);

  void set_params(const SolverParams & params);
  const SolverParams & params() const { return p_; }

  // --- utility -----------------------------------------------------------
  static double polyeval(const Eigen::VectorXd & coeffs, double x);
  static Eigen::VectorXd polyfit(
    const Eigen::VectorXd & xvals, const Eigen::VectorXd & yvals, int order);

  // --- delay-compensation helpers ----------------------------------------
  // Propagate the 6-D MPCC state forward n_steps using constant controls
  // (delta_cmd_last, v_target, v_s_last).
  Eigen::VectorXd predict_n_steps(
    double v_actual,
    double delta_actual,
    double delta_cmd_last,
    double s_in,
    double v_s_last,
    double v_target,
    int    n_steps) const;

  Eigen::VectorXd predict_one_step(
    double v_actual,
    double delta_actual,
    double delta_cmd_last,
    double s_in,
    double v_s_last,
    double v_target) const;

  // --- solver ------------------------------------------------------------
  void reset_warm_start();

  SolverResult solve(
    const Eigen::VectorXd & state,
    const Eigen::VectorXd & coeffs,
    const SolveOverrides  & ov = {}) const;

private:
  SolverParams p_;
  mutable bool has_warm_start_ = false;
  // Cached decision variables: [delta_cmd(N-1), v_target(N-1), v_s(N-1)]
  mutable std::vector<double> warm_vars_;
};

}  // namespace mpc_tracking
