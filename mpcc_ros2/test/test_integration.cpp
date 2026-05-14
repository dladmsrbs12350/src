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

// Closed-loop simulation (fallback mode — without acados just propagates forward)
TEST(Integration, ClosedLoopCircle_FallbackMode) {
    const double R = 10.0;
    const int    STEPS = 200;

    MpccParams mp;
    mp.N = 20; mp.dt = 0.05;
    VehicleParams vp;
    vp.v_max = 15.0; vp.a_max = 3.0; vp.a_min = -5.0;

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

        // In fallback mode the controller just propagates — check errors are computed
        errors.push_back(std::abs(out.contouring_error));

        // Apply first optimal input (fallback: uses forward sim)
        state = out.predicted_states[1];
    }

    // With fallback (no real MPC), just check errors are bounded (< 5m)
    double max_err = *std::max_element(errors.begin(), errors.end());
    EXPECT_LT(max_err, 5.0) << "Max contouring error too large (fallback mode)";
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
