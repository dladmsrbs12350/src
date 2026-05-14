#include "mpc_tracking/tracking_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mpc_tracking
{

namespace
{

// First and second derivatives of a polynomial at x.
void poly_derivatives(
  const Eigen::VectorXd & coeffs, double x, double & dfdx, double & d2fdx2)
{
  dfdx   = 0.0;
  d2fdx2 = 0.0;

  double xp1 = 1.0;
  for (Eigen::Index i = 1; i < coeffs.size(); ++i) {
    dfdx += static_cast<double>(i) * coeffs[i] * xp1;
    xp1  *= x;
  }
  double xp2 = 1.0;
  for (Eigen::Index i = 2; i < coeffs.size(); ++i) {
    d2fdx2 += static_cast<double>(i * (i - 1)) * coeffs[i] * xp2;
    xp2    *= x;
  }
}

}  // namespace

TrackingController::TrackingController()
: solver_(std::make_unique<MpcSolver>(cfg_.solver))
{}

void TrackingController::set_config(const ControllerConfig & cfg)
{
  cfg_ = cfg;
  if (!solver_) {
    solver_ = std::make_unique<MpcSolver>(cfg_.solver);
  } else {
    // Sync s_max with the polynomial's valid domain.
    cfg_.solver.s_max = cfg_.max_polyfit_distance;
    solver_->set_params(cfg_.solver);
  }
}

void TrackingController::reset_last_command()
{
  last_steering_      = 0.0;
  last_target_speed_  = 0.0;
  last_virtual_speed_ = 0.0;
  if (solver_) solver_->reset_warm_start();
}

ControllerOutput TrackingController::compute(
  const VehicleState & state, const nav_msgs::msg::Path & path)
{
  ControllerOutput out;
  if (!state.valid || path.poses.empty()) {
    return out;
  }

  // ── 1. Transform path points to vehicle frame ─────────────────────────
  const double cos_y = std::cos(-state.yaw);
  const double sin_y = std::sin(-state.yaw);

  std::vector<double> xs, ys;
  xs.reserve(cfg_.max_polyfit_points);
  ys.reserve(cfg_.max_polyfit_points);

  // Cap the polynomial window to the horizon reach (+50% margin).
  // Floor at 1 m so there are always enough points for a stable fit.
  const double horizon_distance =
    state.v * static_cast<double>(cfg_.solver.horizon) * cfg_.solver.dt;
  const double effective_max = std::clamp(
    horizon_distance * 1.5, 1.0, cfg_.max_polyfit_distance);
  const double max_d2 = effective_max * effective_max;

  for (const auto & p : path.poses) {
    const double dx = p.pose.position.x - state.x;
    const double dy = p.pose.position.y - state.y;
    const double vx = dx * cos_y - dy * sin_y;
    const double vy = dy * cos_y + dx * sin_y;
    if (vx < 0.0) continue;
    if (dx * dx + dy * dy > max_d2) continue;
    xs.push_back(vx);
    ys.push_back(vy);
    if (xs.size() >= cfg_.max_polyfit_points) break;
  }

  if (xs.size() < cfg_.min_polyfit_points ||
      static_cast<int>(xs.size()) < cfg_.polyfit_order + 1) {
    return out;
  }

  const Eigen::VectorXd xv = Eigen::Map<Eigen::VectorXd>(xs.data(), xs.size());
  const Eigen::VectorXd yv = Eigen::Map<Eigen::VectorXd>(ys.data(), ys.size());
  out.coeffs = MpcSolver::polyfit(xv, yv, cfg_.polyfit_order);

  if (out.coeffs.size() < 2) {
    return out;  // rank-deficient fit (all points on the same x)
  }
  last_coeffs_ = out.coeffs;

  // ── 2. Diagnostic errors (NOT solver states in MPCC) ─────────────────
  // These are computed for logging and human interpretation only.
  out.cte = MpcSolver::polyeval(out.coeffs, 0.0);
  double dfdx0 = 0.0, d2fdx2_0 = 0.0;
  poly_derivatives(out.coeffs, 0.0, dfdx0, d2fdx2_0);
  out.epsi = -std::atan(dfdx0);

  // ── 3. Curvature-based speed cap ─────────────────────────────────────
  double kappa_max = 0.0;
  out.v_cap = std::numeric_limits<double>::infinity();

  if (cfg_.enable_curvature_planner && cfg_.curvature_samples > 0 &&
      out.coeffs.size() >= 3)
  {
    const double lookahead = std::min(cfg_.curvature_lookahead,
                                      cfg_.max_polyfit_distance);
    for (int i = 0; i <= cfg_.curvature_samples; ++i) {
      const double xq = lookahead * static_cast<double>(i) /
                        static_cast<double>(cfg_.curvature_samples);
      double dfdx = 0.0, d2fdx2 = 0.0;
      poly_derivatives(out.coeffs, xq, dfdx, d2fdx2);
      const double denom = std::pow(1.0 + dfdx * dfdx, 1.5);
      const double kappa = std::abs(d2fdx2) / std::max(denom, 1e-9);
      kappa_max = std::max(kappa_max, kappa);
    }
    if (kappa_max > 1e-6) {
      out.v_cap = std::sqrt(cfg_.max_lateral_accel / kappa_max);
      out.v_cap = std::max(out.v_cap, cfg_.curvature_v_floor);
    }
  }
  out.curvature_max = kappa_max;

  // ── 4. Effective overrides for the solver ────────────────────────────
  SolveOverrides ov;
  const double nominal_ref_v    = cfg_.solver.ref_v;
  const double effective_ref_v  = std::min(nominal_ref_v, out.v_cap);
  if (effective_ref_v < nominal_ref_v) {
    ov.has_ref_v = true;
    ov.ref_v     = effective_ref_v;
  }
  const double nominal_speed_max    = cfg_.solver.speed_max;
  const double effective_speed_max  = std::min(nominal_speed_max, out.v_cap);
  if (effective_speed_max < nominal_speed_max) {
    ov.has_speed_max = true;
    ov.speed_max     = effective_speed_max;
  }
  out.ref_v_effective = effective_ref_v;

  // ── 5. Choose wheel angle for delay-compensation prediction ──────────
  const double delta_for_prediction = state.delta_actual_valid
    ? state.delta_actual : last_steering_;
  out.delta_actual_used = delta_for_prediction;

  // ── 6. Build initial MPCC state: [x=0, y=0, ψ=0, v, δ_a, s=0] ───────
  // Vehicle is at origin of its own frame; polynomial starts at s=0.
  Eigen::VectorXd s0;
  if (cfg_.use_delay_compensation && cfg_.delay_steps > 0) {
    s0 = solver_->predict_n_steps(
      state.v,
      delta_for_prediction,
      last_steering_,
      0.0,                  // s starts at polynomial origin
      last_virtual_speed_,
      last_target_speed_,
      cfg_.delay_steps);
  } else {
    s0.resize(MpcSolver::kStateSize);
    s0 << 0.0, 0.0, 0.0, state.v, delta_for_prediction, 0.0;
  }

  // ── 7. Solve ──────────────────────────────────────────────────────────
  const auto result = solver_->solve(s0, out.coeffs, ov);

  out.ok                = result.ok;
  out.cost              = result.cost;
  out.steering_rad      = result.steering;
  out.target_speed_mps  = result.target_speed;
  out.virtual_speed_mps = result.virtual_speed;
  out.pred_x_vehicle    = result.pred_x;
  out.pred_y_vehicle    = result.pred_y;
  out.pred_s            = result.pred_s;

  if (out.ok) {
    last_steering_      = out.steering_rad;
    last_target_speed_  = out.target_speed_mps;
    last_virtual_speed_ = out.virtual_speed_mps;
  }

  return out;
}

}  // namespace mpc_tracking
