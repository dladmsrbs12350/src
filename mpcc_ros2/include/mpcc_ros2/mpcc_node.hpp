#pragma once
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/float64.hpp>

#include "mpcc_ros2/types.hpp"
#include "mpcc_ros2/path_handler.hpp"
#include "mpcc_ros2/mpcc_controller.hpp"

#include <memory>
#include <mutex>

namespace mpcc {

class MpccNode : public rclcpp::Node {
public:
    explicit MpccNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    // ── Subscribers ──────────────────────────────────────────────────────
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr     odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr         path_sub_;

    // ── Publishers ───────────────────────────────────────────────────────
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr      cmd_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr            pred_path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr         contour_err_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr         progress_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr         solve_time_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;

    // ── Control timer ────────────────────────────────────────────────────
    rclcpp::TimerBase::SharedPtr control_timer_;

    // ── State ─────────────────────────────────────────────────────────────
    std::mutex               state_mutex_;
    VehicleState             current_state_;
    bool                     has_state_ = false;

    std::unique_ptr<MpccController> controller_;
    std::shared_ptr<PathHandler>    path_;

    MpccParams   mpcc_params_;
    VehicleParams veh_params_;

    // ── Callbacks ─────────────────────────────────────────────────────────
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);
    void controlLoop();

    // ── Helpers ───────────────────────────────────────────────────────────
    void loadParams();
    void publishPredictedPath(const MpccSolverOutput& out);
    void publishViz(const MpccSolverOutput& out);
    geometry_msgs::msg::Twist toTwist(const VehicleInput& u,
                                      const VehicleState& state) const;
};

}  // namespace mpcc
