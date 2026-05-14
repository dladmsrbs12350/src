#include "mpcc_ros2/mpcc_node.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <cmath>

namespace mpcc {

// ── Constructor ────────────────────────────────────────────────────────────

MpccNode::MpccNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("mpcc_node", options)
{
    loadParams();

    // Subscribers
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&MpccNode::odomCallback, this, std::placeholders::_1));

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        "/reference_path", 1,
        std::bind(&MpccNode::pathCallback, this, std::placeholders::_1));

    // Publishers
    cmd_vel_pub_    = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    pred_path_pub_  = create_publisher<nav_msgs::msg::Path>("/mpcc/predicted_path", 10);
    contour_err_pub_ = create_publisher<std_msgs::msg::Float64>("/mpcc/contouring_error", 10);
    progress_pub_   = create_publisher<std_msgs::msg::Float64>("/mpcc/progress", 10);
    solve_time_pub_ = create_publisher<std_msgs::msg::Float64>("/mpcc/solve_time_ms", 10);
    viz_pub_        = create_publisher<visualization_msgs::msg::MarkerArray>("/mpcc/viz", 10);

    // Control timer at 1/dt Hz
    auto period_ms = std::chrono::milliseconds(
        static_cast<int>(mpcc_params_.dt * 1000.0));
    control_timer_ = create_wall_timer(
        period_ms, std::bind(&MpccNode::controlLoop, this));

    controller_ = std::make_unique<MpccController>(mpcc_params_, veh_params_);
    RCLCPP_INFO(get_logger(), "MpccNode initialized (dt=%.3f s, N=%d)",
                mpcc_params_.dt, mpcc_params_.N);
}

// ── loadParams ─────────────────────────────────────────────────────────────

void MpccNode::loadParams() {
    // MPCC params
    mpcc_params_.N             = declare_parameter("mpcc.horizon",       20);
    mpcc_params_.dt            = declare_parameter("mpcc.dt",            0.05);
    mpcc_params_.q_contouring  = declare_parameter("mpcc.q_contouring",  50.0);
    mpcc_params_.q_lag         = declare_parameter("mpcc.q_lag",         10.0);
    mpcc_params_.q_progress    = declare_parameter("mpcc.q_progress",    0.5);
    mpcc_params_.r_accel       = declare_parameter("mpcc.r_accel",       0.1);
    mpcc_params_.r_steer_rate  = declare_parameter("mpcc.r_steer_rate",  0.1);
    mpcc_params_.r_path_speed  = declare_parameter("mpcc.r_path_speed",  0.01);

    // Vehicle params
    veh_params_.l_f          = declare_parameter("vehicle.wheelbase_front", 1.2);
    veh_params_.l_r          = declare_parameter("vehicle.wheelbase_rear",  1.4);
    veh_params_.v_max        = declare_parameter("vehicle.v_max",          15.0);
    veh_params_.a_max        = declare_parameter("vehicle.a_max",           3.0);
    veh_params_.a_min        = declare_parameter("vehicle.a_min",          -5.0);
    veh_params_.delta_max    = declare_parameter("vehicle.delta_max",       0.45);
    veh_params_.delta_dot_max = declare_parameter("vehicle.delta_dot_max",  0.5);
}

// ── odomCallback ──────────────────────────────────────────────────────────

void MpccNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    current_state_.X = msg->pose.pose.position.x;
    current_state_.Y = msg->pose.pose.position.y;

    // Extract yaw from quaternion
    tf2::Quaternion q;
    tf2::fromMsg(msg->pose.pose.orientation, q);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_state_.phi = yaw;

    // Speed from linear velocity
    current_state_.v = std::hypot(msg->twist.twist.linear.x,
                                  msg->twist.twist.linear.y);
    has_state_ = true;
}

// ── pathCallback ──────────────────────────────────────────────────────────

void MpccNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    if (msg->poses.empty()) return;

    std::vector<Eigen::Vector2d> pts;
    pts.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
        pts.emplace_back(pose.pose.position.x, pose.pose.position.y);
    }

    auto new_path = std::make_shared<PathHandler>();
    try {
        new_path->buildFromWaypoints(pts);
    } catch (const std::exception& e) {
        RCLCPP_WARN(get_logger(), "Path build failed: %s", e.what());
        return;
    }

    path_ = new_path;
    controller_->setPath(path_);
    RCLCPP_INFO(get_logger(), "New path loaded: %.1f m, %zu waypoints",
                path_->totalLength(), pts.size());
}

// ── controlLoop ───────────────────────────────────────────────────────────

void MpccNode::controlLoop() {
    if (!has_state_ || !controller_->hasPath()) return;

    VehicleState state;
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state = current_state_;
    }

    MpccSolverOutput out = controller_->solve(state);

    if (out.solver_status != 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "MPCC solver returned status %d", out.solver_status);
    }

    // Publish commands
    cmd_vel_pub_->publish(toTwist(out.u0, state));

    // Publish diagnostics
    {
        std_msgs::msg::Float64 msg;
        msg.data = out.contouring_error;
        contour_err_pub_->publish(msg);
        msg.data = state.theta;
        progress_pub_->publish(msg);
        msg.data = out.solve_time_ms;
        solve_time_pub_->publish(msg);
    }

    publishPredictedPath(out);
    publishViz(out);
}

// ── toTwist ───────────────────────────────────────────────────────────────

geometry_msgs::msg::Twist MpccNode::toTwist(const VehicleInput& u,
                                             const VehicleState& state) const {
    geometry_msgs::msg::Twist twist;
    double v_next = state.v + u.a * mpcc_params_.dt;
    v_next = std::clamp(v_next, 0.0, veh_params_.v_max);
    double delta_next = state.delta + u.delta_dot * mpcc_params_.dt;
    delta_next = std::clamp(delta_next, -veh_params_.delta_max, veh_params_.delta_max);

    // Approximate omega from bicycle model: omega = v / L * tan(delta)
    double L = veh_params_.wheelbase();
    double omega = (L > 1e-3) ? v_next / L * std::tan(delta_next) : 0.0;

    twist.linear.x  = v_next;
    twist.angular.z = omega;
    return twist;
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

void MpccNode::publishViz(const MpccSolverOutput& out) {
    visualization_msgs::msg::MarkerArray ma;

    // Contouring error arrow
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp    = now();
    marker.ns              = "mpcc";
    marker.id              = 0;
    marker.type            = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action          = visualization_msgs::msg::Marker::ADD;
    marker.scale.z         = 0.3;
    marker.color.r = 1.0; marker.color.g = 1.0; marker.color.b = 0.0; marker.color.a = 1.0;
    marker.pose.position.z = 1.5;
    marker.text = "e_c=" + std::to_string(out.contouring_error).substr(0, 6) + "m";
    ma.markers.push_back(marker);

    viz_pub_->publish(ma);
}

}  // namespace mpcc
