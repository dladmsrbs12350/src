#include <gtest/gtest.h>
#include "mpcc_ros2/path_handler.hpp"
#include <cmath>

using namespace mpcc;

// Helper: build a closed circle of given radius with n points.
// Adds an extra closing point so the spline covers the full circumference.
static std::vector<Eigen::Vector2d> makeCircle(double R, int n) {
    std::vector<Eigen::Vector2d> pts;
    for (int i = 0; i <= n; ++i) {  // i=n gives same angle as i=0 → closes loop
        double a = 2.0 * M_PI * i / n;
        pts.emplace_back(R * std::cos(a), R * std::sin(a));
    }
    return pts;
}

// Helper: straight line
static std::vector<Eigen::Vector2d> makeLine(double len, int n) {
    std::vector<Eigen::Vector2d> pts;
    for (int i = 0; i < n; ++i)
        pts.emplace_back(len * i / (n - 1), 0.0);
    return pts;
}

// ── Tests ──────────────────────────────────────────────────────────────────

TEST(PathHandler, RequiresAtLeast3Points) {
    PathHandler ph;
    std::vector<Eigen::Vector2d> pts{{0,0},{1,0}};
    EXPECT_THROW(ph.buildFromWaypoints(pts), std::runtime_error);
}

TEST(PathHandler, StraightLineLength) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 5));
    EXPECT_NEAR(ph.totalLength(), 10.0, 0.05);
}

TEST(PathHandler, StraightLineTangent) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    for (double s = 0.5; s < 9.5; s += 1.0) {
        Eigen::Vector2d t = ph.tangent(s);
        EXPECT_NEAR(t.x(), 1.0, 1e-6) << "s=" << s;
        EXPECT_NEAR(t.y(), 0.0, 1e-6) << "s=" << s;
    }
}

TEST(PathHandler, StraightLineNormalPerpendicularToTangent) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    for (double s = 0.5; s < 9.5; s += 2.0) {
        Eigen::Vector2d t = ph.tangent(s);
        Eigen::Vector2d n = ph.normal(s);
        EXPECT_NEAR(t.dot(n), 0.0, 1e-6);
        EXPECT_NEAR(n.norm(), 1.0, 1e-6);
    }
}

TEST(PathHandler, PositionOnLine) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    for (double s = 0.0; s <= 10.0; s += 2.0) {
        Eigen::Vector2d p = ph.position(s);
        EXPECT_NEAR(p.x(), s, 0.01) << "s=" << s;
        EXPECT_NEAR(p.y(), 0.0, 1e-4);
    }
}

TEST(PathHandler, ProjectOnLine) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    // Point directly above the line
    Eigen::Vector2d pt(5.0, 1.0);
    double theta = ph.project(pt, 4.0);
    EXPECT_NEAR(theta, 5.0, 0.05);
}

TEST(PathHandler, CircleArcLength) {
    const double R = 5.0;
    PathHandler ph;
    ph.buildFromWaypoints(makeCircle(R, 40));
    double expected = 2.0 * M_PI * R;
    EXPECT_NEAR(ph.totalLength(), expected, 0.5)  // ~1% accuracy with 40 pts
        << "Circle arc length mismatch";
}

TEST(PathHandler, CircleCurvature) {
    const double R = 5.0;
    PathHandler ph;
    ph.buildFromWaypoints(makeCircle(R, 50));
    // Sample curvature at several points — should be ~1/R
    for (double s = 1.0; s < 25.0; s += 4.0) {
        double kappa = ph.curvature(s);
        EXPECT_NEAR(std::abs(kappa), 1.0 / R, 0.05)
            << "Curvature error at s=" << s;
    }
}

TEST(PathHandler, ProjectConverges) {
    PathHandler ph;
    // Simple curved path with enough points for a good spline
    std::vector<Eigen::Vector2d> pts = {{0,0},{2,0},{4,0},{6,0},{8,0},{10,0}};
    ph.buildFromWaypoints(pts);
    // Project a point directly above the midpoint of the path
    Eigen::Vector2d pt(5.0, 0.5);
    double theta = ph.project(pt, 4.0);
    Eigen::Vector2d p_ref = ph.position(theta);
    // The projected reference point x should be near 5.0, y near 0
    EXPECT_NEAR(p_ref.x(), 5.0, 0.15);
    EXPECT_NEAR(p_ref.y(), 0.0, 0.05);
}

TEST(PathHandler, ComputeErrors_OnPath) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    VehicleState s{};
    s.X = 5.0; s.Y = 0.0; s.theta = 5.0;
    double e_c, e_l;
    ph.computeErrors(s, e_c, e_l);
    EXPECT_NEAR(e_c, 0.0, 0.05);  // on the path → contouring error ≈ 0
    EXPECT_NEAR(e_l, 0.0, 0.1);   // on path → lag error ≈ 0
}

TEST(PathHandler, ComputeErrors_LateralOffset) {
    PathHandler ph;
    ph.buildFromWaypoints(makeLine(10.0, 6));
    VehicleState s{};
    s.X = 5.0; s.Y = 1.0; s.theta = 5.0;  // 1m to the left
    double e_c, e_l;
    ph.computeErrors(s, e_c, e_l);
    EXPECT_NEAR(e_c, 1.0, 0.05);   // lateral (contouring) error = 1 m
    EXPECT_NEAR(e_l, 0.0, 0.1);    // no longitudinal error
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
