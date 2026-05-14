#include "mpc_tracking/erp42_bridge.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mpc_tracking
{

Erp42Bridge::Erp42Bridge(rclcpp::Node * node, const BridgeConfig & cfg)
: node_(node),
  logger_(node->get_logger().get_child("erp42_bridge")),
  cfg_(cfg)
{
  rclcpp::QoS cmd_qos(1);
  cmd_qos.transient_local();
  command_pub_ = node_->create_publisher<erp42_racing_msgs::msg::ControlCommand>(
    cfg_.control_topic, cmd_qos);

  feedback_sub_ = node_->create_subscription<erp42_racing_msgs::msg::Feedback>(
    cfg_.feedback_topic, rclcpp::QoS(10),
    std::bind(&Erp42Bridge::feedback_callback, this, std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "Bridge ready. cmd=%s feedback=%s max_v=%.2f m/s max_steer=%.2f rad sign_flip=%d",
    cfg_.control_topic.c_str(), cfg_.feedback_topic.c_str(),
    cfg_.max_speed_mps, cfg_.max_steering_rad,
    static_cast<int>(cfg_.steering_sign_flip));
}

void Erp42Bridge::set_config(const BridgeConfig & cfg)
{
  cfg_ = cfg;
}

void Erp42Bridge::feedback_callback(erp42_racing_msgs::msg::Feedback::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  last_feedback_       = *msg;
  last_feedback_stamp_ = node_->now();
}

std::optional<erp42_racing_msgs::msg::Feedback> Erp42Bridge::latest_feedback() const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_;
}

double Erp42Bridge::measured_speed_mps(double fallback) const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_ ? last_feedback_->speed : fallback;
}

double Erp42Bridge::measured_steering_rad(double fallback) const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_ ? last_feedback_->steering : fallback;
}

double Erp42Bridge::measured_steering_model_frame(double fallback) const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  if (!last_feedback_) return fallback;
  return cfg_.steering_sign_flip ? -last_feedback_->steering : last_feedback_->steering;
}

bool Erp42Bridge::has_feedback() const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_.has_value();
}

bool Erp42Bridge::emergency_stop_active() const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_ && last_feedback_->emergency_stop;
}

bool Erp42Bridge::manual_mode_active() const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  return last_feedback_ && last_feedback_->manual_mode;
}

double Erp42Bridge::feedback_age_seconds(const rclcpp::Time & now) const
{
  std::lock_guard<std::mutex> lk(fb_mutex_);
  if (!last_feedback_) return std::numeric_limits<double>::infinity();
  return (now - last_feedback_stamp_).seconds();
}

Erp42Bridge::PublishedCommand Erp42Bridge::publish_command(
  double target_speed_mps, double steering_rad)
{
  double v     = std::clamp(target_speed_mps, 0.0, cfg_.max_speed_mps);
  double steer = cfg_.steering_sign_flip ? -steering_rad : steering_rad;
  steer += cfg_.steering_offset_rad;
  steer  = std::clamp(steer, -cfg_.max_steering_rad, cfg_.max_steering_rad);

  erp42_racing_msgs::msg::ControlCommand cmd;
  if (v <= cfg_.stop_speed_threshold_mps) {
    cmd.speed    = 0.0;
    cmd.steering = 0.0;
    cmd.brake    = static_cast<uint8_t>(std::clamp(cfg_.brake_stop, 0, 100));
  } else {
    cmd.speed    = v;
    cmd.steering = steer;
    cmd.brake    = static_cast<uint8_t>(std::clamp(cfg_.brake_idle, 0, 100));
  }
  command_pub_->publish(cmd);

  PublishedCommand pub;
  pub.speed_mps    = cmd.speed;
  pub.steering_rad = cmd.steering;
  pub.brake        = cmd.brake;
  pub.published    = true;
  return pub;
}

Erp42Bridge::PublishedCommand Erp42Bridge::publish_stop()
{
  erp42_racing_msgs::msg::ControlCommand cmd;
  cmd.speed    = 0.0;
  cmd.steering = 0.0;
  cmd.brake    = static_cast<uint8_t>(std::clamp(cfg_.brake_stop, 0, 100));
  command_pub_->publish(cmd);

  PublishedCommand pub;
  pub.speed_mps    = cmd.speed;
  pub.steering_rad = cmd.steering;
  pub.brake        = cmd.brake;
  pub.published    = true;
  return pub;
}

}  // namespace mpc_tracking
