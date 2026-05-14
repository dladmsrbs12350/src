#pragma once

#include <erp42_racing_msgs/msg/control_command.hpp>
#include <erp42_racing_msgs/msg/feedback.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <optional>
#include <string>

namespace mpc_tracking
{

struct BridgeConfig
{
  double max_speed_mps              = 5.5;
  double max_steering_rad           = 0.3491;
  bool   steering_sign_flip         = true;
  double steering_offset_rad        = 0.0;
  int    brake_idle                 = 0;
  int    brake_stop                 = 99;
  double stop_speed_threshold_mps   = 0.05;
  std::string control_topic         = "/erp42_racing/control_command";
  std::string feedback_topic        = "/erp42_racing/feedback";
  bool   use_feedback_speed         = true;
};

class Erp42Bridge
{
public:
  struct PublishedCommand
  {
    double speed_mps    = 0.0;
    double steering_rad = 0.0;
    int    brake        = 0;
    bool   published    = false;
  };

  Erp42Bridge(rclcpp::Node * node, const BridgeConfig & cfg);

  void set_config(const BridgeConfig & cfg);
  const BridgeConfig & config() const { return cfg_; }

  std::optional<erp42_racing_msgs::msg::Feedback> latest_feedback() const;
  double measured_speed_mps(double fallback = 0.0) const;
  double measured_steering_rad(double fallback = 0.0) const;
  double measured_steering_model_frame(double fallback = 0.0) const;
  bool has_feedback() const;
  bool emergency_stop_active() const;
  bool manual_mode_active() const;
  double feedback_age_seconds(const rclcpp::Time & now) const;

  PublishedCommand publish_command(double target_speed_mps, double steering_rad);
  PublishedCommand publish_stop();

private:
  void feedback_callback(erp42_racing_msgs::msg::Feedback::ConstSharedPtr msg);

  rclcpp::Node *  node_;
  rclcpp::Logger  logger_;
  BridgeConfig    cfg_;

  rclcpp::Publisher<erp42_racing_msgs::msg::ControlCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<erp42_racing_msgs::msg::Feedback>::SharedPtr    feedback_sub_;

  mutable std::mutex fb_mutex_;
  std::optional<erp42_racing_msgs::msg::Feedback> last_feedback_;
  rclcpp::Time last_feedback_stamp_{0, 0, RCL_ROS_TIME};
};

}  // namespace mpc_tracking
