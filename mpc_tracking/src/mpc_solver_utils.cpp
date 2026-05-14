#include "mpc_tracking/mpc_solver.hpp"

#include <Eigen/SVD>

#include <cassert>
#include <cmath>
#include <limits>

namespace mpc_tracking
{

double MpcSolver::polyeval(const Eigen::VectorXd & coeffs, double x)
{
  double result = 0.0;
  double xp = 1.0;
  for (int i = 0; i < coeffs.size(); ++i) {
    result += coeffs[i] * xp;
    xp *= x;
  }
  return result;
}

Eigen::VectorXd MpcSolver::polyfit(
  const Eigen::VectorXd & xvals, const Eigen::VectorXd & yvals, int order)
{
  assert(xvals.size() == yvals.size());
  if (order < 1 || order > xvals.size() - 1) {
    return Eigen::VectorXd();
  }

  Eigen::MatrixXd A(xvals.size(), order + 1);
  for (int j = 0; j < xvals.size(); ++j) {
    double xp = 1.0;
    for (int i = 0; i <= order; ++i) {
      A(j, i) = xp;
      xp *= xvals(j);
    }
  }

  // SVD for robust conditioning check on the Vandermonde matrix.
  Eigen::BDCSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const auto & sv = svd.singularValues();
  const double sigma_max = sv(0);
  const double sigma_min = sv(sv.size() - 1);

  // Condition number > 1e8 loses ~8 digits of floating-point precision.
  // This fires when path points are clustered, making higher-order terms
  // unidentifiable. Recurse to a lower order rather than fitting noise.
  constexpr double kMaxCond = 1.0e8;
  const bool ill_conditioned =
    !std::isfinite(sigma_min) ||
    sigma_min <= 1.0e-12 * std::max(sigma_max, 1.0) ||
    (sigma_max / sigma_min) > kMaxCond;

  if (ill_conditioned) {
    return polyfit(xvals, yvals, order - 1);
  }
  return svd.solve(yvals);
}

}  // namespace mpc_tracking
