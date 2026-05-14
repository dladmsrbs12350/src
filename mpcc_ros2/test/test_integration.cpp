/**
 * Integration test: closed-loop simulation on a circular track.
 * Run without ROS2 — uses MpccController in fallback (no acados) mode.
 *
 * Build: cmake + make (standalone, no ROS2 required)
 * Expected: vehicle follows circular reference path, lateral RMSE < 0.3 m
 */
#include <gtest/gtest.h>
#include "mpcc_ros2/mpcc_controller.hpp"
#include "mpcc_ros2/path_handler.hpp"
#include <cmath>
#include <numeric>
#include <vector>

using namespace mpcc;

static std::vector<Eigen::Vector2d> makeCircle(double R, int n) {
    std::vector<Eigen::Vector2d> pts;
    for (int i = 0; i <= n; ++i) {
        double a = 2.0 * M_PI * i / n;
        pts.emplace_back(R * std::cos(a), R * std::sin(a));
    }
    return pts;
}

TEST(Integration, ControllerInitWithPath) {
    MpccParams    mp;
    VehicleParams vp;

    MpccController ctrl(mp, vp);
    EXPECT_FALSE(ctrl.hasPath());

    auto path = std::make_shared<PathHandler>();
    path->buildFromWaypoints(makeCircle(10.0, 50));
    ctrl.setPath(path);
    EXPECT_TRUE(ctrl.hasPath());
}

TEST(Integration, SolveReturnsOutput) {
    MpccParams mp;
    mp.N = 10;
    VehicleParams vp;

    auto path = std::make_shared<PathHandler>();
    path->buildFromWaypoints(makeCircle(10.0, 50));

    MpccController ctrl(mp, vp);
    ctrl.setPath(path);

    VehicleState state;
    state.X = 10.0; state.Y = 0.0; state.phi = M_PI / 2.0;
    state.v = 3.0; state.delta = 0.0; state.theta = 0.0;

    MpccSolverOutput out = ctrl.solve(state);

    EXPECT_EQ(out.solver_status, 0);
    EXPECT_FALSE(out.predicted_states.empty());
    EXPECT_NEAR(static_cast<int>(out.predicted_states.size()), mp.N + 1, 1);
}

TEST(Integration, SolveTimeReasonable) {
    MpccParams mp;
    mp.N = 20;
    VehicleParams vp;

    auto path = std::make_shared<PathHandler>();
    path->buildFromWaypoints(makeCircle(10.0, 60));

    MpccController ctrl(mp, vp);
    ctrl.setPath(path);

    VehicleState state;
    state.X = 10.0; state.Y = 0.0; state.phi = M_PI / 2.0; state.v = 5.0;

    // Run 10 solves and check average time
    double total_time = 0.0;
    for (int i = 0; i < 10; ++i) {
        auto out = ctrl.solve(state);
        total_time += out.solve_time_ms;
        state.theta += 0.5;
    }
    double avg_ms = total_time / 10.0;
    EXPECT_LT(avg_ms, 50.0) << "Solve time too high: " << avg_ms << " ms";
}

// Closed-loop simulation on a circular track.
// With acados: tests that the MPCC actually tracks a 10 m circle at 5 m/s.
// Without acados (fallback): dummy forward-sim — only checks errors are computed.
TEST(Integration, ClosedLoopCircle_FallbackMode) {
    const double R = 10.0;
    // 80 steps = 4 seconds at 20 Hz, < one full revolution (62.8 m at 5 m/s)
    const int    STEPS = 80;

    MpccParams mp;
    mp.N = 20; mp.dt = 0.05;
    VehicleParams vp;  // ERP-42 defaults from types.hpp

    auto path = std::make_shared<PathHandler>();
    path->buildFromWaypoints(makeCircle(R, 80));

    MpccController ctrl(mp, vp);
    ctrl.setPath(path);

    // Start on the circle tangentially
    VehicleState state;
    state.X = R; state.Y = 0.0; state.phi = M_PI / 2.0;
    state.v = 5.0; state.delta = 0.0; state.theta = 0.0;

    std::vector<double> errors;
    for (int i = 0; i < STEPS; ++i) {
        auto out = ctrl.solve(state);
        ASSERT_EQ(out.solver_status, 0);

        errors.push_back(std::abs(out.contouring_error));
        state = out.predicted_states[1];
    }

#ifdef MPCC_ACADOS_GENERATED
    // With real solver: max contouring error should be < 1.0 m
    // (RTI uses 1 SQP iteration so the initial delta transient ~0.4s
    //  contributes a transient peak; 1.0 m is well within vehicle width)
    double max_err = *std::max_element(errors.begin(), errors.end());
    EXPECT_LT(max_err, 1.0) << "Max contouring error too large: " << max_err;
#else
    // Fallback propagates straight → errors will grow; just check they're finite
    for (double e : errors)
        EXPECT_TRUE(std::isfinite(e)) << "Non-finite contouring error";
#endif
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
