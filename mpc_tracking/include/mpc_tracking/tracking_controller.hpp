#pragma once

#include "mpc_tracking/mpc_solver.hpp"

#include <nav_msgs/msg/path.hpp>
#include <rclcpp/time.hpp>

#include <memory>
#include <vector>

namespace mpc_tracking
{

struct ControllerConfig
{
  SolverParams solver;

  int         polyfit_order        = 3;
  std::size_t max_polyfit_points   = 20;
  std::size_t min_polyfit_points   = 4;
  double      max_polyfit_distance = 8.0;
  bool        use_delay_compensation = true;
  int         delay_steps          = 2;

  bool   enable_curvature_planner  = true;
  double max_lateral_accel         = 2.0;
  double curvature_v_floor         = 0.5;
  double curvature_lookahead       = 5.0;
  int    curvature_samples         = 10;
};

struct VehicleState
{
  double x                  = 0.0;
  double y                  = 0.0;
  double yaw                = 0.0;
  double v                  = 0.0;
  double delta_actual       = 0.0;
  bool   delta_actual_valid = false;
  bool   valid              = false;
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
};

struct ControllerOutput
{
  bool ok = false;

  // Polynomial fit
  Eigen::VectorXd coeffs;

  // Diagnostic errors (computed from polynomial for logging; NOT solver states)
  double cte  = 0.0;    // cross-track error  = polyeval(coeffs, 0)
  double epsi = 0.0;    // heading error       = -atan(coeffs[1])

  // Solver outputs
  double steering_rad       = 0.0;
  double target_speed_mps   = 0.0;
  double virtual_speed_mps  = 0.0;   // MPCC v_s[0]
  double cost               = 0.0;

  // Curvature planner
  double curvature_max      = 0.0;
  double v_cap              = 0.0;
  double ref_v_effective    = 0.0;

  // Actuator state used for delay-comp prediction
  double delta_actual_used  = 0.0;

  // Predicted trajectory (vehicle frame)
  std::vector<double> pred_x_vehicle;
  std::vector<double> pred_y_vehicle;
  std::vector<double> pred_s;
};

class TrackingController
{
public:
  TrackingController();

  void set_config(const ControllerConfig & cfg);
  const ControllerConfig & config() const { return cfg_; }

  ControllerOutput compute(
    const VehicleState & state,
    const nav_msgs::msg::Path & path);

  void reset_last_command();

  double last_steering()      const { return last_steering_; }
  double last_target_speed()  const { return last_target_speed_; }
  double last_virtual_speed() const { return last_virtual_speed_; }

private:
  ControllerConfig         cfg_;
  std::unique_ptr<MpcSolver> solver_;

  double last_steering_      = 0.0;
  double last_target_speed_  = 0.0;
  double last_virtual_speed_ = 0.0;
  Eigen::VectorXd last_coeffs_;
};

}  // namespace mpc_tracking
