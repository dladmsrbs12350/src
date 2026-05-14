#pragma once

#include "mpc_tracking/erp42_bridge.hpp"
#include "mpc_tracking/tracking_controller.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace mpc_tracking
{

class MpcTrackingNode : public rclcpp::Node
{
public:
  explicit MpcTrackingNode(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MpcTrackingNode() = default;

private:
  void declare_parameters();
  void load_parameters();

  rcl_interfaces::msg::SetParametersResult on_param_change(
    const std::vector<rclcpp::Parameter> & params);

  void odom_callback(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void path_callback(nav_msgs::msg::Path::ConstSharedPtr msg);
  void speed_override_callback(std_msgs::msg::Float64::ConstSharedPtr msg);

  void control_step();
  void broadcast_tf(const VehicleState & state);
  void publish_predicted_path(const ControllerOutput & out, const VehicleState & state);
  void publish_reference_marker(const ControllerOutput & out, const VehicleState & state);
  void write_csv_row(
    const rclcpp::Time & t_now,
    const char * status,
    const VehicleState & state,
    double v_odom,
    double fb_age,
    double odom_age,
    double path_age,
    double delta_cmd_last,
    const ControllerOutput & out,
    const Erp42Bridge::PublishedCommand & pub,
    const std::optional<double> & override_speed);

  // --- components --------------------------------------------------------
  std::unique_ptr<Erp42Bridge>                bridge_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  TrackingController                          controller_;

  // --- subscriptions / publishers / timer --------------------------------
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr   odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr       path_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr    speed_override_sub_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr              predicted_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr  reference_marker_pub_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // --- shared state (protected by data_mutex_) ---------------------------
  mutable std::mutex data_mutex_;
  VehicleState         latest_state_;
  nav_msgs::msg::Path  latest_path_;
  rclcpp::Time         latest_path_stamp_{0, 0, RCL_ROS_TIME};
  double               latest_odom_twist_v_ = 0.0;
  std::optional<double> target_speed_override_;
  rclcpp::Time          target_speed_override_stamp_{0, 0, RCL_ROS_TIME};

  // --- config (from parameters) ------------------------------------------
  std::string map_frame_;
  std::string base_frame_;
  std::string odom_topic_;
  std::string path_topic_;
  std::string speed_override_topic_;
  double control_rate_hz_              = 50.0;
  double watchdog_odom_timeout_s_      = 0.5;
  double watchdog_path_timeout_s_      = 0.5;
  double watchdog_feedback_timeout_s_  = 0.5;
  double speed_override_timeout_s_     = 0.5;
  bool   publish_tf_                   = false;
  bool   respect_emergency_stop_       = true;
  bool   respect_manual_mode_          = true;
  bool   use_feedback_speed_           = true;

  // --- CSV logger --------------------------------------------------------
  bool      logging_enabled_           = false;
  int       logging_flush_every_       = 25;
  int       logging_rows_since_flush_  = 0;
  std::ofstream csv_file_;
};

}  // namespace mpc_tracking
