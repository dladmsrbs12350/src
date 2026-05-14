#pragma once
#include "mpcc_ros2/types.hpp"
#include "mpcc_ros2/path_handler.hpp"
#include <memory>
#include <string>

// Forward-declare acados solver types to avoid including generated headers here.
struct mpcc_solver_capsule;

namespace mpcc {

// Wraps the acados-generated MPCC solver.
// Thread-safety: single-threaded only (acados solver is not reentrant).
class MpccController {
public:
    explicit MpccController(const MpccParams& mpcc_params,
                            const VehicleParams& veh_params);
    ~MpccController();

    // Non-copyable
    MpccController(const MpccController&) = delete;
    MpccController& operator=(const MpccController&) = delete;

    // Set reference path. Must be called before solve().
    void setPath(std::shared_ptr<PathHandler> path);

    // Run one MPC solve cycle.
    // Returns optimal first input and full predicted trajectory.
    MpccSolverOutput solve(const VehicleState& state);

    bool hasPath() const { return path_ != nullptr && path_->isReady(); }

private:
    MpccParams   mpcc_params_;
    VehicleParams veh_params_;

    std::shared_ptr<PathHandler> path_;
    VehicleInput prev_input_;
    double       theta_est_ = 0.0;   // current arc-length estimate

    // Warm-start solution (shifted on each solve)
    std::vector<VehicleInput> warm_inputs_;
    std::vector<VehicleState> warm_states_;

    // acados solver handle (opaque pointer)
    mpcc_solver_capsule* capsule_ = nullptr;

    void initSolver();
    void updateReference(const VehicleState& state);
    void shiftWarmStart();
    VehicleState simulateStep(const VehicleState& x, const VehicleInput& u) const;
};

}  // namespace mpcc
