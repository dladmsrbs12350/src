#include "mpcc_ros2/mpcc_node.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <iomanip>

namespace mpcc {

// ── Constructor ────────────────────────────────────────────────────────────

MpccNode::MpccNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("mpcc_node", options)
{
    loadParams();

    // ── Subscribers ────────────────────────────────────────────────────────
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&MpccNode::odomCallback, this, std::placeholders::_1));

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/reference_path", 1,
        std::bind(&MpccNode::pathCallback, this, std::placeholders::_1));

    // ERP-42 feedback: v, delta, safety flags (100 Hz from hardware/sim)
    feedback_sub_ = create_subscription<erp42_racing_msgs::msg::Feedback>(
        "/erp42_racing/feedback", 10,
        std::bind(&MpccNode::feedbackCallback, this, std::placeholders::_1));

    // ── Publishers ─────────────────────────────────────────────────────────
    cmd_pub_         = create_publisher<erp42_racing_msgs::msg::ControlCommand>(
                           "/erp42_racing/control_command", 10);
    pred_path_pub_   = create_publisher<nav_msgs::msg::Path>("/mpcc/predicted_path", 10);
    contour_err_pub_ = create_publisher<std_msgs::msg::Float64>("/mpcc/contouring_error", 10);
    lag_err_pub_     = create_publisher<std_msgs::msg::Float64>("/mpcc/lag_error", 10);
    progress_pub_    = create_publisher<std_msgs::msg::Float64>("/mpcc/progress", 10);
    solve_time_pub_  = create_publisher<std_msgs::msg::Float64>("/mpcc/solve_time_ms", 10);
    speed_ref_pub_   = create_publisher<std_msgs::msg::Float64>("/mpcc/speed_ref", 10);
    steer_ref_pub_   = create_publisher<std_msgs::msg::Float64>("/mpcc/steer_ref", 10);
    safety_pub_      = create_publisher<std_msgs::msg::Bool>("/mpcc/safety_halt", 10);
    viz_pub_         = create_publisher<visualization_msgs::msg::MarkerArray>("/mpcc/viz", 10);

    // ── Control timer ──────────────────────────────────────────────────────
    auto period_ms = std::chrono::milliseconds(
        static_cast<int>(mpcc_params_.dt * 1000.0));
    control_timer_ = create_wall_timer(
        period_ms, std::bind(&MpccNode::controlLoop, this));

    controller_ = std::make_unique<MpccController>(mpcc_params_, veh_params_);

    RCLCPP_INFO(get_logger(),
        "MpccNode (ERP-42) initialized: dt=%.3fs N=%d L=%.3fm v_max=%.1fm/s delta_max=%.1fdeg",
        mpcc_params_.dt, mpcc_params_.N,
        veh_params_.wheelbase(), veh_params_.v_max,
        veh_params_.delta_max * 180.0 / M_PI);
}

// ── loadParams ─────────────────────────────────────────────────────────────

void MpccNode::loadParams() {
    mpcc_params_.N             = declare_parameter("mpcc.horizon",       20);
    mpcc_params_.dt            = declare_parameter("mpcc.dt",            0.05);
    mpcc_params_.q_contouring  = declare_parameter("mpcc.q_contouring",  50.0);
    mpcc_params_.q_lag         = declare_parameter("mpcc.q_lag",         10.0);
    mpcc_params_.q_progress    = declare_parameter("mpcc.q_progress",    0.5);
    mpcc_params_.r_accel       = declare_parameter("mpcc.r_accel",       0.1);
    mpcc_params_.r_steer_rate  = declare_parameter("mpcc.r_steer_rate",  0.1);
    mpcc_params_.r_path_speed  = declare_parameter("mpcc.r_path_speed",  0.01);

    // ERP-42 physical parameters
    veh_params_.l_f           = declare_parameter("vehicle.wheelbase_front", 0.606);
    veh_params_.l_r           = declare_parameter("vehicle.wheelbase_rear",  0.606);
    veh_params_.v_max         = declare_parameter("vehicle.v_max",           5.5);
    veh_params_.a_max         = declare_parameter("vehicle.a_max",           2.0);
    veh_params_.a_min         = declare_parameter("vehicle.a_min",          -3.0);
    veh_params_.delta_max     = declare_parameter("vehicle.delta_max",       0.349);  // 20 deg
    veh_params_.delta_dot_max = declare_parameter("vehicle.delta_dot_max",   0.3);
}

// ── odomCallback ──────────────────────────────────────────────────────────
// Provides position (X, Y) and heading (phi) from SLAM/GPS/wheel odometry.

void MpccNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    current_state_.X = msg->pose.pose.position.x;
    current_state_.Y = msg->pose.pose.position.y;

    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_state_.phi = yaw;

    // Odom velocity is kept as fallback only; feedbackCallback overwrites v.
    if (!feedback_.received) {
        current_state_.v = std::hypot(msg->twist.twist.linear.x,
                                      msg->twist.twist.linear.y);
    }
    has_odom_ = true;
}

// ── feedbackCallback ──────────────────────────────────────────────────────
// Core state fusion: replaces model-estimated v and delta with sensor values.
//
// Why this matters:
//   delta (steering angle) is a state in the bicycle model. If we use the
//   model-integrated estimate, actuator lag / deadband / calibration error
//   accumulates. Using feedback.steering directly eliminates this drift.
//
//   speed from the encoder is lower-noise than differentiating wheel odometry
//   and is unaffected by GPS/LiDAR outages.

void MpccNode::feedbackCallback(const erp42_racing_msgs::msg::Feedback::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(feedback_mutex_);

    feedback_.speed         = msg->speed;
    feedback_.steering      = msg->steering;
    feedback_.brake         = msg->brake;
    feedback_.emergency_stop = msg->emergency_stop;
    feedback_.manual_mode   = msg->manual_mode;
    feedback_.received      = true;
    feedback_.last_stamp    = now();

    // Propagate v and delta into MPCC state so the solver has up-to-date values
    // even if odom arrives at a lower rate.
    // Apply 1-pole LPF on delta to suppress encoder noise / hardware jitter:
    //   delta_filt[k] = α·delta_filt[k-1] + (1-α)·delta_raw[k]
    // α = 0.65 → τ ≈ 75 ms at 20 Hz.  Speed is not filtered (encoder is clean).
    {
        std::lock_guard<std::mutex> slock(state_mutex_);
        current_state_.v     = msg->speed;
        current_state_.delta = kSteerLpfAlpha * current_state_.delta
                             + (1.0 - kSteerLpfAlpha) * msg->steering;
    }

    // Log safety transitions
    if (msg->emergency_stop) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "[ERP-42] EMERGENCY STOP active — halting MPCC output");
    }
    if (msg->manual_mode) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "[ERP-42] Manual mode — MPCC output suppressed");
    }
}

// ── pathCallback ──────────────────────────────────────────────────────────

void MpccNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    if (msg->poses.empty()) return;

    std::vector<Eigen::Vector2d> pts;
    pts.reserve(msg->poses.size());
    for (const auto& pose : msg->poses)
        pts.emplace_back(pose.pose.position.x, pose.pose.position.y);

    auto new_path = std::make_shared<PathHandler>();
    try {
        new_path->buildFromWaypoints(pts);
    } catch (const std::exception& e) {
        RCLCPP_WARN(get_logger(), "Path build failed: %s", e.what());
        return;
    }
    path_ = new_path;
    controller_->setPath(path_);
    RCLCPP_INFO(get_logger(), "New path: %.1f m, %zu waypoints",
                path_->totalLength(), pts.size());
}

// ── isSafetyHalt ──────────────────────────────────────────────────────────

bool MpccNode::isSafetyHalt() const {
    std::lock_guard<std::mutex> lock(feedback_mutex_);

    if (feedback_.emergency_stop) return true;
    if (feedback_.manual_mode)    return true;

    // Feedback watchdog: if hardware stops sending, stop immediately
    if (feedback_.received) {
        double elapsed = (now() - feedback_.last_stamp).seconds();
        if (elapsed > kFeedbackTimeoutSec) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                "[ERP-42] Feedback timeout (%.2fs > %.2fs) — halting",
                elapsed, kFeedbackTimeoutSec);
            return true;
        }
    }
    return false;
}

// ── fuseState ─────────────────────────────────────────────────────────────

VehicleState MpccNode::fuseState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    // current_state_ already has v and delta updated by feedbackCallback.
    // Return a copy for use in this control cycle.
    return current_state_;
}

// ── controlLoop ───────────────────────────────────────────────────────────

void MpccNode::controlLoop() {
    // Publish safety status regardless
    {
        std_msgs::msg::Bool safety_msg;
        safety_msg.data = isSafetyHalt();
        safety_pub_->publish(safety_msg);
    }

    if (isSafetyHalt()) {
        // Publish zero-speed, zero-steer, full-stop command
        erp42_racing_msgs::msg::ControlCommand stop_cmd;
        stop_cmd.speed    = 0.0;
        stop_cmd.steering = 0.0;
        stop_cmd.brake    = 100;
        cmd_pub_->publish(stop_cmd);
        return;
    }

    if (!has_odom_ || !controller_->hasPath()) return;

    VehicleState state = fuseState();
    MpccSolverOutput out = controller_->solve(state);

    if (out.solver_status != 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "MPCC solver status %d", out.solver_status);
    }

    cmd_pub_->publish(toControlCommand(out.u0, state));
    publishDiagnostics(out, state);
    publishPredictedPath(out);
    publishViz(out, state);
}

// ── toControlCommand ──────────────────────────────────────────────────────
// Convert MPCC optimal input [a, delta_dot, v_theta] → ERP-42 ControlCommand.
//
// ERP-42 interface:
//   speed    [m/s]   : target longitudinal speed
//   steering [rad]   : target steering angle (NOT rate — direct angle command)
//   brake    [0-100] : 0 = free, 100 = max brake
//
// State fusion benefit: because delta comes from feedback.steering (not model
// estimate), the steering command is applied relative to the real current angle.

erp42_racing_msgs::msg::ControlCommand MpccNode::toControlCommand(
    const VehicleInput& u, const VehicleState& state) const
{
    const double dt = mpcc_params_.dt;

    // Target speed: integrate acceleration over dt
    double v_cmd = state.v + u.a * dt;
    v_cmd = std::clamp(v_cmd, 0.0, veh_params_.v_max);

    // Target steering: integrate steering rate from actual current angle
    // (state.delta = feedback.steering, so this tracks the real actuator)
    double delta_cmd = state.delta + u.delta_dot * dt;
    delta_cmd = std::clamp(delta_cmd, -veh_params_.delta_max, veh_params_.delta_max);

    // Brake: use when decelerating
    //   a < 0  → map [-a_min, 0] linearly to [100, 0]
    //   additionally hold brake if speed near zero to prevent roll
    uint8_t brake = 0;
    if (u.a < 0.0) {
        double ratio = std::clamp(-u.a / (-veh_params_.a_min), 0.0, 1.0);
        brake = static_cast<uint8_t>(std::round(ratio * 100.0));
    }
    if (v_cmd < 0.05 && state.v < 0.1) {
        brake = std::max(brake, static_cast<uint8_t>(20));  // hold brake at standstill
    }

    erp42_racing_msgs::msg::ControlCommand cmd;
    cmd.speed    = v_cmd;
    cmd.steering = delta_cmd;
    cmd.brake    = brake;
    return cmd;
}

// ── publishDiagnostics ────────────────────────────────────────────────────

void MpccNode::publishDiagnostics(const MpccSolverOutput& out,
                                   const VehicleState& state) {
    auto pub = [&](auto& publisher, double val) {
        std_msgs::msg::Float64 m; m.data = val; publisher->publish(m);
    };
    pub(contour_err_pub_, out.contouring_error);
    pub(lag_err_pub_,     out.lag_error);
    pub(progress_pub_,    state.theta);
    pub(solve_time_pub_,  out.solve_time_ms);

    if (!out.predicted_inputs.empty()) {
        const double dt = mpcc_params_.dt;
        pub(speed_ref_pub_, state.v + out.u0.a * dt);
        pub(steer_ref_pub_, state.delta + out.u0.delta_dot * dt);
    }
}

// ── publishPredictedPath ──────────────────────────────────────────────────

void MpccNode::publishPredictedPath(const MpccSolverOutput& out) {
    if (out.predicted_states.empty()) return;

    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp    = now();
    path_msg.header.frame_id = "map";

    for (const auto& s : out.predicted_states) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path_msg.header;
        ps.pose.position.x = s.X;
        ps.pose.position.y = s.Y;
        tf2::Quaternion q;
        q.setRPY(0, 0, s.phi);
        ps.pose.orientation = tf2::toMsg(q);
        path_msg.poses.push_back(ps);
    }
    pred_path_pub_->publish(path_msg);
}

// ── publishViz ────────────────────────────────────────────────────────────

void MpccNode::publishViz(const MpccSolverOutput& out, const VehicleState& state) {
    visualization_msgs::msg::MarkerArray ma;
    auto make_text = [&](int id, double z, const std::string& text,
                         float r, float g, float b) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "map";
        m.header.stamp    = now();
        m.ns              = "mpcc";
        m.id              = id;
        m.type            = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        m.action          = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = state.X;
        m.pose.position.y = state.Y;
        m.pose.position.z = z;
        m.scale.z         = 0.25;
        m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 1.0;
        m.text = text;
        ma.markers.push_back(m);
    };

    auto fmt = [](double v, int prec = 3) {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(prec) << v;
        return ss.str();
    };

    make_text(0, 1.8, "e_c=" + fmt(out.contouring_error) + "m",       1.0f, 1.0f, 0.0f);
    make_text(1, 1.5, "e_l=" + fmt(out.lag_error) + "m",              0.8f, 0.8f, 1.0f);
    make_text(2, 1.2, "v="   + fmt(state.v, 2) + "m/s",               0.0f, 1.0f, 0.5f);
    make_text(3, 0.9, "δ="   + fmt(state.delta * 180.0 / M_PI, 1) + "°", 1.0f, 0.6f, 0.0f);

    // Safety indicator
    if (isSafetyHalt()) {
        make_text(4, 2.2, "!! SAFETY HALT !!", 1.0f, 0.0f, 0.0f);
    }

    viz_pub_->publish(ma);
}

}  // namespace mpcc
