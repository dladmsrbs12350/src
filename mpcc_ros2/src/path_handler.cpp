#include "mpcc_ros2/path_handler.hpp"
#include <Eigen/Dense>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <stdexcept>

namespace mpcc {

// ── Build ──────────────────────────────────────────────────────────────────

void PathHandler::buildFromWaypoints(const std::vector<Eigen::Vector2d>& pts) {
    if (pts.size() < 3)
        throw std::runtime_error("PathHandler: at least 3 waypoints required");

    // Chord-length parameterization (initial parameter values)
    const int n = static_cast<int>(pts.size());
    std::vector<double> chord(n, 0.0);
    for (int i = 1; i < n; ++i)
        chord[i] = chord[i - 1] + (pts[i] - pts[i - 1]).norm();

    buildSpline(pts, chord);
}

void PathHandler::buildSpline(const std::vector<Eigen::Vector2d>& pts,
                               const std::vector<double>& t) {
    const int n = static_cast<int>(pts.size());
    const int m = n - 1;  // number of segments

    // Solve tridiagonal system for second derivatives (natural cubic spline).
    // Using Eigen for simplicity; m-1 internal unknowns.
    Eigen::VectorXd hx(m), hy(m);
    Eigen::VectorXd ax(n), ay(n);
    for (int i = 0; i < n; ++i) { ax(i) = pts[i].x(); ay(i) = pts[i].y(); }

    // h[i] = t[i+1] - t[i]
    Eigen::VectorXd h(m);
    for (int i = 0; i < m; ++i) h(i) = t[i + 1] - t[i];

    // Build tridiagonal system for x and y separately
    auto solveSpline = [&](const Eigen::VectorXd& a) -> Eigen::VectorXd {
        // natural spline: M[0]=M[n-1]=0
        int sz = n - 2;
        if (sz <= 0) {
            return Eigen::VectorXd::Zero(n);
        }
        Eigen::MatrixXd A = Eigen::MatrixXd::Zero(sz, sz);
        Eigen::VectorXd rhs(sz);
        for (int i = 0; i < sz; ++i) {
            A(i, i) = 2.0 * (h(i) + h(i + 1));
            if (i > 0)     A(i, i - 1) = h(i);
            if (i < sz - 1) A(i, i + 1) = h(i + 1);
            rhs(i) = 6.0 * ((a(i + 2) - a(i + 1)) / h(i + 1) -
                             (a(i + 1) - a(i))     / h(i));
        }
        Eigen::VectorXd M_inner = A.ldlt().solve(rhs);
        Eigen::VectorXd M(n);
        M(0) = 0.0; M(n - 1) = 0.0;
        for (int i = 0; i < sz; ++i) M(i + 1) = M_inner(i);
        return M;
    };

    Eigen::VectorXd Mx = solveSpline(ax);
    Eigen::VectorXd My = solveSpline(ay);

    // Convert second-derivative representation to polynomial coefficients
    // p(s) = a + b*(s-t[i]) + c*(s-t[i])^2 + d*(s-t[i])^3
    segments_.clear();
    segments_.reserve(m);

    for (int i = 0; i < m; ++i) {
        Segment seg;
        double hi = h(i);
        seg.a = pts[i];
        seg.b = Eigen::Vector2d(
            (ax(i + 1) - ax(i)) / hi - hi / 6.0 * (2.0 * Mx(i) + Mx(i + 1)),
            (ay(i + 1) - ay(i)) / hi - hi / 6.0 * (2.0 * My(i) + My(i + 1)));
        seg.c = Eigen::Vector2d(Mx(i) / 2.0, My(i) / 2.0);
        seg.d = Eigen::Vector2d((Mx(i + 1) - Mx(i)) / (6.0 * hi),
                                (My(i + 1) - My(i)) / (6.0 * hi));
        seg.s_start = 0.0;  // placeholder; filled below
        seg.ds      = 0.0;
        segments_.push_back(seg);
    }

    // Compute true arc-length per segment via Gaussian quadrature (5-point)
    const double gl_t[] = {-0.906179, -0.538469, 0.0, 0.538469, 0.906179};
    const double gl_w[] = { 0.236927,  0.478629, 0.568889, 0.478629, 0.236927};

    double cumulative = 0.0;
    for (int i = 0; i < m; ++i) {
        Segment& seg = segments_[i];
        double hi = h(i);
        double arc = 0.0;
        for (int q = 0; q < 5; ++q) {
            double s_local = hi * (gl_t[q] + 1.0) / 2.0;
            Eigen::Vector2d dp = seg.b + 2.0 * seg.c * s_local + 3.0 * seg.d * s_local * s_local;
            arc += gl_w[q] * dp.norm();
        }
        arc *= hi / 2.0;
        seg.s_start = cumulative;
        seg.ds      = arc;
        cumulative += arc;
    }
    total_length_ = cumulative;
}

// ── Locate ─────────────────────────────────────────────────────────────────

std::pair<int, double> PathHandler::locate(double theta) const {
    // Clamp to valid range
    theta = std::clamp(theta, 0.0, total_length_);

    // Binary search for segment
    int lo = 0, hi = static_cast<int>(segments_.size()) - 1;
    while (lo < hi) {
        int mid = (lo + hi + 1) / 2;
        if (segments_[mid].s_start <= theta) lo = mid; else hi = mid - 1;
    }
    const Segment& seg = segments_[lo];
    double t_local = (seg.ds > 1e-12) ? (theta - seg.s_start) / seg.ds : 0.0;
    t_local = std::clamp(t_local, 0.0, 1.0);
    return {lo, t_local};
}

// ── Query ──────────────────────────────────────────────────────────────────

Eigen::Vector2d PathHandler::position(double theta) const {
    auto [idx, t] = locate(theta);
    const Segment& s = segments_[idx];
    // scale local parameter to chord length
    double s_local = t * s.ds;
    return s.a + s.b * s_local + s.c * s_local * s_local + s.d * s_local * s_local * s_local;
}

Eigen::Vector2d PathHandler::tangent(double theta) const {
    auto [idx, t] = locate(theta);
    const Segment& seg = segments_[idx];
    double s_local = t * seg.ds;
    Eigen::Vector2d dp = seg.b + 2.0 * seg.c * s_local + 3.0 * seg.d * s_local * s_local;
    double n = dp.norm();
    return (n > 1e-12) ? dp / n : Eigen::Vector2d(1.0, 0.0);
}

Eigen::Vector2d PathHandler::normal(double theta) const {
    Eigen::Vector2d t = tangent(theta);
    return {-t.y(), t.x()};  // 90° left rotation
}

double PathHandler::heading(double theta) const {
    Eigen::Vector2d t = tangent(theta);
    return std::atan2(t.y(), t.x());
}

double PathHandler::curvature(double theta) const {
    auto [idx, t_] = locate(theta);
    const Segment& seg = segments_[idx];
    double s = t_ * seg.ds;
    Eigen::Vector2d dp  = seg.b + 2.0 * seg.c * s + 3.0 * seg.d * s * s;
    Eigen::Vector2d ddp = 2.0 * seg.c + 6.0 * seg.d * s;
    double norm3 = std::pow(dp.norm(), 3.0);
    if (norm3 < 1e-18) return 0.0;
    return (dp.x() * ddp.y() - dp.y() * ddp.x()) / norm3;
}

PathReference PathHandler::reference(double theta) const {
    PathReference ref;
    Eigen::Vector2d p = position(theta);
    ref.X_ref   = p.x();
    ref.Y_ref   = p.y();
    ref.psi_ref = heading(theta);
    ref.kappa   = curvature(theta);
    return ref;
}

// ── Project ────────────────────────────────────────────────────────────────

double PathHandler::project(const Eigen::Vector2d& pos, double theta_hint) const {
    if (segments_.empty()) return 0.0;

    // Wrap hint modulo total length so closed/circular paths work correctly
    // even when the path-progress variable has accumulated beyond one lap.
    if (total_length_ > 1e-9 && theta_hint > total_length_)
        theta_hint = std::fmod(theta_hint, total_length_);

    double theta = std::clamp(theta_hint, 0.0, total_length_);

    // Newton-Raphson iteration: minimize (P(theta) - pos) · T(theta) = 0
    for (int iter = 0; iter < 15; ++iter) {
        Eigen::Vector2d p = position(theta);
        Eigen::Vector2d t = tangent(theta);
        double f  = (p - pos).dot(t);

        // Derivative: f'(theta) ≈ |P'(theta)|^2 + (P-pos)·P'' ≈ 1 (unit tangent)
        // Approximate with 1.0 for first iteration, refine with finite diff
        double f_prime = 1.0;
        double eps = 1e-4;
        if (theta + eps <= total_length_) {
            Eigen::Vector2d t2 = tangent(theta + eps);
            // d/dtheta [(P-pos)·T] ≈ T·T + (P-pos)·dT/dtheta ≈ 1
            double f2 = (position(theta + eps) - pos).dot(t2);
            f_prime = (f2 - f) / eps;
            if (std::abs(f_prime) < 1e-6) f_prime = 1.0;
        }

        double step = -f / f_prime;
        // Limit step size to avoid jumping over segments
        step = std::clamp(step, -2.0, 2.0);
        theta = std::clamp(theta + step, 0.0, total_length_);

        if (std::abs(f) < 1e-6) break;
    }
    return theta;
}

// ── Errors ────────────────────────────────────────────────────────────────

void PathHandler::computeErrors(const VehicleState& state,
                                double& e_c, double& e_l) const {
    Eigen::Vector2d pos(state.X, state.Y);
    double theta = project(pos, state.theta);

    Eigen::Vector2d ref = position(theta);
    Eigen::Vector2d err = pos - ref;
    Eigen::Vector2d n   = normal(theta);
    Eigen::Vector2d t   = tangent(theta);

    e_c = n.dot(err);  // lateral (contouring) error
    e_l = t.dot(err);  // longitudinal (lag) error
}

}  // namespace mpcc
