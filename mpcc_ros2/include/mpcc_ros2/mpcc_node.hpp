#pragma once
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>

#include <erp42_racing_msgs/msg/feedback.hpp>
#include <erp42_racing_msgs/msg/control_command.hpp>

#include "mpcc_ros2/types.hpp"
#include "mpcc_ros2/path_handler.hpp"
#include "mpcc_ros2/mpcc_controller.hpp"

#include <memory>
#include <mutex>
#include <chrono>

namespace mpcc {

// ── ERP-42 safety / sensor fusion state ─────────────────────────────────────
struct Erp42FeedbackState {
    double speed    = 0.0;
    double steering = 0.0;
    uint8_t brake   = 0;
    bool emergency_stop = false;
    bool manual_mode    = false;
    bool received       = false;
    rclcpp::Time last_stamp;
};

class MpccNode : public rclcpp::Node {
public:
    explicit MpccNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    // ── Subscribers ──────────────────────────────────────────────────────
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr                        odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr                            path_sub_;
    rclcpp::Subscription<erp42_racing_msgs::msg::Feedback>::SharedPtr               feedback_sub_;

    // ── Publishers ───────────────────────────────────────────────────────
    // Primary control output — ERP-42 native command
    rclcpp::Publisher<erp42_racing_msgs::msg::ControlCommand>::SharedPtr            cmd_pub_;

    // Diagnostics
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr                               pred_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            contour_err_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            lag_err_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            progress_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            solve_time_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            speed_ref_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr                            steer_ref_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr                               safety_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr              viz_pub_;

    // ── Control timer ────────────────────────────────────────────────────
    rclcpp::TimerBase::SharedPtr control_timer_;

    // ── State ─────────────────────────────────────────────────────────────
    std::mutex             state_mutex_;
    VehicleState           current_state_;
    bool                   has_odom_     = false;

    std::mutex             feedback_mutex_;
    Erp42FeedbackState     feedback_;
    static constexpr double kFeedbackTimeoutSec = 0.5;   // 500 ms watchdog
    // Steering LPF: τ ≈ 75 ms at 20 Hz (1 – e^(-dt/τ) ≈ 0.49 → alpha 0.51)
    // Filters ERP-42 encoder noise without adding perceptible lag at low speed.
    static constexpr double kSteerLpfAlpha     = 0.65;  // keep 65% old value

    std::unique_ptr<MpccController> controller_;
    std::shared_ptr<PathHandler>    path_;

    MpccParams   mpcc_params_;
    VehicleParams veh_params_;

    // ── Callbacks ─────────────────────────────────────────────────────────
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
    void feedbackCallback(const erp42_racing_msgs::msg::Feedback::SharedPtr msg);
    void controlLoop();

    // ── Helpers ───────────────────────────────────────────────────────────
    void loadParams();

    // Fuse /odom (X,Y,phi) with feedback (v,delta) into VehicleState
    VehicleState fuseState() const;

    // Build ControlCommand from MPCC optimal input + current state
    erp42_racing_msgs::msg::ControlCommand toControlCommand(
        const VehicleInput& u, const VehicleState& state) const;

    // True if feedback watchdog expired or e-stop/manual_mode active
    bool isSafetyHalt() const;

    void publishDiagnostics(const MpccSolverOutput& out, const VehicleState& state);
    void publishPredictedPath(const MpccSolverOutput& out);
    void publishViz(const MpccSolverOutput& out, const VehicleState& state);
};

}  // namespace mpcc
