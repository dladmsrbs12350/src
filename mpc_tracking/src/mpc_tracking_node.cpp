#include "mpc_tracking/mpc_tracking_node.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <limits>
#include <sstream>

namespace mpc_tracking
{

namespace
{

double quat_to_yaw(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tq(q.x, q.y, q.z, q.w);
  if (tq.length2() < 1e-12) return 0.0;
  tq.normalize();
  double roll, pitch, yaw;
  tf2::Matrix3x3(tq).getRPY(roll, pitch, yaw);
  return yaw;
}

std::string expand_home(const std::string & path)
{
  if (path.empty() || path[0] != '~') return path;
  const char * home = std::getenv("HOME");
  if (!home) return path;
  return std::string(home) + path.substr(1);
}

std::string timestamp_compact()
{
  const auto t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return oss.str();
}

// One row per control_step.
// New MPCC columns vs. the original MPC log:
//   - cte / epsi remain (computed from polynomial, for continuity)
//   - v_s_solver replaces nothing – it is a new column
constexpr const char * kCsvHeader =
  "t_ros_sec,status,"
  "x,y,yaw,"
  "v_state,v_odom,v_feedback,"
  "delta_actual_fb_hw,delta_actual_used_model,delta_actual_valid,delta_cmd_last,"
  "cte,epsi,c0,c1,c2,c3,"
  "kappa_max,v_cap,ref_v_effective,"
  "v_target_solver,v_s_solver,delta_cmd_solver,solver_cost,solver_ok,"
  "cmd_speed_pub,cmd_steering_pub_hw,cmd_brake_pub,cmd_published,"
  "speed_override,override_active,"
  "fb_age_s,odom_age_s,path_age_s,"
  "emergency_stop,manual_mode";

}  // namespace

MpcTrackingNode::MpcTrackingNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mpc_tracking_node", options)
{
  declare_parameters();
  load_parameters();

  BridgeConfig bcfg;
  bcfg.max_speed_mps          = get_parameter("bridge.max_speed_mps").as_double();
  bcfg.max_steering_rad       =
    get_parameter("bridge.max_steering_deg").as_double() * M_PI / 180.0;
  bcfg.steering_sign_flip     = get_parameter("bridge.steering_sign_flip").as_bool();
  bcfg.steering_offset_rad    =
    get_parameter("bridge.steering_offset_deg").as_double() * M_PI / 180.0;
  bcfg.brake_idle             = static_cast<int>(get_parameter("bridge.brake_idle").as_int());
  bcfg.brake_stop             = static_cast<int>(get_parameter("bridge.brake_stop").as_int());
  bcfg.stop_speed_threshold_mps =
    get_parameter("bridge.stop_speed_threshold_mps").as_double();
  bcfg.control_topic          = get_parameter("bridge.control_topic").as_string();
  bcfg.feedback_topic         = get_parameter("bridge.feedback_topic").as_string();
  bcfg.use_feedback_speed     = use_feedback_speed_;

  bridge_          = std::make_unique<Erp42Bridge>(this, bcfg);
  tf_broadcaster_  = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::SensorDataQoS(),
    std::bind(&MpcTrackingNode::odom_callback, this, std::placeholders::_1));
  path_sub_ = create_subscription<nav_msgs::msg::Path>(
    path_topic_, rclcpp::QoS(1),
    std::bind(&MpcTrackingNode::path_callback, this, std::placeholders::_1));
  speed_override_sub_ = create_subscription<std_msgs::msg::Float64>(
    speed_override_topic_, rclcpp::QoS(1),
    std::bind(&MpcTrackingNode::speed_override_callback, this, std::placeholders::_1));

  predicted_pub_ = create_publisher<nav_msgs::msg::Path>(
    "/mpc_tracking/predicted_path", rclcpp::QoS(1));
  reference_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
    "/mpc_tracking/reference_polynomial", rclcpp::QoS(1));

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  control_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&MpcTrackingNode::control_step, this));

  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&MpcTrackingNode::on_param_change, this, std::placeholders::_1));

  logging_enabled_      = get_parameter("logging.enable").as_bool();
  logging_flush_every_  = std::max(
    1, static_cast<int>(get_parameter("logging.flush_every").as_int()));

  if (logging_enabled_) {
    std::string raw_path = get_parameter("logging.path").as_string();
    const bool append_ts = get_parameter("logging.append_timestamp").as_bool();
    if (append_ts) {
      const auto dot = raw_path.find_last_of('.');
      const std::string ts = "_" + timestamp_compact();
      if (dot == std::string::npos) {
        raw_path += ts;
      } else {
        raw_path = raw_path.substr(0, dot) + ts + raw_path.substr(dot);
      }
    }
    const std::string expanded = expand_home(raw_path);
    csv_file_.open(expanded, std::ios::out | std::ios::trunc);
    if (!csv_file_.is_open()) {
      RCLCPP_ERROR(get_logger(),
        "Failed to open CSV log '%s'. Logging disabled. "
        "Hint: create the parent directory first.", expanded.c_str());
      logging_enabled_ = false;
    } else {
      csv_file_ << kCsvHeader << '\n';
      csv_file_.flush();
      RCLCPP_INFO(get_logger(), "CSV logging -> %s", expanded.c_str());
    }
  }

  RCLCPP_INFO(get_logger(),
    "mpc_tracking_node (MPCC) up. rate=%.1f Hz odom=%s path=%s override=%s",
    control_rate_hz_, odom_topic_.c_str(), path_topic_.c_str(),
    speed_override_topic_.c_str());
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::declare_parameters()
{
  declare_parameter<std::string>("map_frame",  "map");
  declare_parameter<std::string>("base_frame", "base_link");
  declare_parameter<std::string>("odom_topic", "/odom");
  declare_parameter<std::string>("path_topic", "/local_path");
  declare_parameter<std::string>(
    "speed_override_topic", "/mpc_tracking/target_speed_override");

  declare_parameter<double>("control_rate_hz", 50.0);
  declare_parameter<double>("watchdog.odom_timeout_s",     0.5);
  declare_parameter<double>("watchdog.path_timeout_s",     0.5);
  declare_parameter<double>("watchdog.feedback_timeout_s", 0.5);
  declare_parameter<double>("speed_override_timeout_s",    0.5);
  declare_parameter<bool>("publish_tf",              false);
  declare_parameter<bool>("respect_emergency_stop",  true);
  declare_parameter<bool>("respect_manual_mode",     true);
  declare_parameter<bool>("use_feedback_speed",      true);

  // MPCC solver
  declare_parameter<int>   ("solver.horizon",      25);
  declare_parameter<double>("solver.dt",           0.02);
  declare_parameter<double>("solver.wheelbase",    1.04);
  declare_parameter<double>("solver.k_v",          0.4);
  declare_parameter<double>("solver.ref_v",        1.0);
  declare_parameter<double>("solver.steer_tau",    0.15);
  declare_parameter<double>("solver.steer_min",   -0.3491);
  declare_parameter<double>("solver.steer_max",    0.3491);
  declare_parameter<double>("solver.speed_min",    0.0);
  declare_parameter<double>("solver.speed_max",    5.5);
  declare_parameter<double>("solver.max_cpu_time", 0.05);
  declare_parameter<double>("solver.s_max",        8.0);

  // MPCC cost weights
  declare_parameter<double>("cost.w_ec",             500.0);
  declare_parameter<double>("cost.w_el",             100.0);
  declare_parameter<double>("cost.w_v",                1.0);
  declare_parameter<double>("cost.w_delta",          100.0);
  declare_parameter<double>("cost.w_progress",         0.1);
  declare_parameter<double>("cost.w_vtarget",        100.0);
  declare_parameter<double>("cost.w_delta_change",  1000.0);
  declare_parameter<double>("cost.w_vtarget_change",   1.0);
  declare_parameter<double>("cost.w_vs_change",       10.0);

  // Controller
  declare_parameter<int>   ("controller.polyfit_order",       3);
  declare_parameter<int>   ("controller.max_polyfit_points",  20);
  declare_parameter<int>   ("controller.min_polyfit_points",   4);
  declare_parameter<double>("controller.max_polyfit_distance", 8.0);
  declare_parameter<bool>  ("controller.use_delay_compensation", true);
  declare_parameter<int>   ("controller.delay_steps",          2);

  declare_parameter<bool>  ("controller.enable_curvature_planner", true);
  declare_parameter<double>("controller.max_lateral_accel",   2.0);
  declare_parameter<double>("controller.curvature_v_floor",   0.5);
  declare_parameter<double>("controller.curvature_lookahead", 5.0);
  declare_parameter<int>   ("controller.curvature_samples",   10);

  // Bridge
  declare_parameter<double>     ("bridge.max_speed_mps",           5.5);
  declare_parameter<double>     ("bridge.max_steering_deg",        20.0);
  declare_parameter<bool>       ("bridge.steering_sign_flip",      true);
  declare_parameter<double>     ("bridge.steering_offset_deg",      0.0);
  declare_parameter<int>        ("bridge.brake_idle",               0);
  declare_parameter<int>        ("bridge.brake_stop",              99);
  declare_parameter<double>     ("bridge.stop_speed_threshold_mps", 0.05);
  declare_parameter<std::string>("bridge.control_topic",  "/erp42_racing/control_command");
  declare_parameter<std::string>("bridge.feedback_topic", "/erp42_racing/feedback");

  // CSV logger
  declare_parameter<bool>       ("logging.enable",           false);
  declare_parameter<std::string>("logging.path",
    "~/mpc_tracking_logs/mpc_tracking_log.csv");
  declare_parameter<bool>("logging.append_timestamp", true);
  declare_parameter<int> ("logging.flush_every",      25);
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::load_parameters()
{
  map_frame_                  = get_parameter("map_frame").as_string();
  base_frame_                 = get_parameter("base_frame").as_string();
  odom_topic_                 = get_parameter("odom_topic").as_string();
  path_topic_                 = get_parameter("path_topic").as_string();
  speed_override_topic_       = get_parameter("speed_override_topic").as_string();
  control_rate_hz_            = std::max(1.0, get_parameter("control_rate_hz").as_double());
  watchdog_odom_timeout_s_    = get_parameter("watchdog.odom_timeout_s").as_double();
  watchdog_path_timeout_s_    = get_parameter("watchdog.path_timeout_s").as_double();
  watchdog_feedback_timeout_s_= get_parameter("watchdog.feedback_timeout_s").as_double();
  speed_override_timeout_s_   = get_parameter("speed_override_timeout_s").as_double();
  publish_tf_                 = get_parameter("publish_tf").as_bool();
  respect_emergency_stop_     = get_parameter("respect_emergency_stop").as_bool();
  respect_manual_mode_        = get_parameter("respect_manual_mode").as_bool();
  use_feedback_speed_         = get_parameter("use_feedback_speed").as_bool();

  ControllerConfig ccfg;

  ccfg.solver.horizon = static_cast<std::size_t>(
    std::max(3, static_cast<int>(get_parameter("solver.horizon").as_int())));
  ccfg.solver.dt          = get_parameter("solver.dt").as_double();
  ccfg.solver.wheelbase   = get_parameter("solver.wheelbase").as_double();
  ccfg.solver.k_v         = get_parameter("solver.k_v").as_double();
  ccfg.solver.ref_v       = get_parameter("solver.ref_v").as_double();
  ccfg.solver.steer_tau   = get_parameter("solver.steer_tau").as_double();
  ccfg.solver.steer_min   = get_parameter("solver.steer_min").as_double();
  ccfg.solver.steer_max   = get_parameter("solver.steer_max").as_double();
  ccfg.solver.speed_min   = get_parameter("solver.speed_min").as_double();
  ccfg.solver.speed_max   = get_parameter("solver.speed_max").as_double();
  ccfg.solver.max_cpu_time= get_parameter("solver.max_cpu_time").as_double();
  ccfg.solver.s_max       = get_parameter("solver.s_max").as_double();

  ccfg.solver.w_ec             = get_parameter("cost.w_ec").as_double();
  ccfg.solver.w_el             = get_parameter("cost.w_el").as_double();
  ccfg.solver.w_v              = get_parameter("cost.w_v").as_double();
  ccfg.solver.w_delta          = get_parameter("cost.w_delta").as_double();
  ccfg.solver.w_progress       = get_parameter("cost.w_progress").as_double();
  ccfg.solver.w_vtarget        = get_parameter("cost.w_vtarget").as_double();
  ccfg.solver.w_delta_change   = get_parameter("cost.w_delta_change").as_double();
  ccfg.solver.w_vtarget_change = get_parameter("cost.w_vtarget_change").as_double();
  ccfg.solver.w_vs_change      = get_parameter("cost.w_vs_change").as_double();

  ccfg.polyfit_order = static_cast<int>(get_parameter("controller.polyfit_order").as_int());
  ccfg.max_polyfit_points = static_cast<std::size_t>(
    std::max(1, static_cast<int>(get_parameter("controller.max_polyfit_points").as_int())));
  ccfg.min_polyfit_points = static_cast<std::size_t>(
    std::max(ccfg.polyfit_order + 1,
             static_cast<int>(get_parameter("controller.min_polyfit_points").as_int())));
  ccfg.max_polyfit_distance    = get_parameter("controller.max_polyfit_distance").as_double();
  ccfg.use_delay_compensation  = get_parameter("controller.use_delay_compensation").as_bool();
  ccfg.delay_steps             = static_cast<int>(
    get_parameter("controller.delay_steps").as_int());

  ccfg.enable_curvature_planner= get_parameter("controller.enable_curvature_planner").as_bool();
  ccfg.max_lateral_accel       = get_parameter("controller.max_lateral_accel").as_double();
  ccfg.curvature_v_floor       = get_parameter("controller.curvature_v_floor").as_double();
  ccfg.curvature_lookahead     = get_parameter("controller.curvature_lookahead").as_double();
  ccfg.curvature_samples       = static_cast<int>(
    get_parameter("controller.curvature_samples").as_int());

  // Keep s_max in sync with the polynomial domain.
  ccfg.solver.s_max = std::min(ccfg.solver.s_max, ccfg.max_polyfit_distance);

  controller_.set_config(ccfg);
}

// ---------------------------------------------------------------------------
rcl_interfaces::msg::SetParametersResult MpcTrackingNode::on_param_change(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & p : params) { (void)p; }

  load_parameters();

  BridgeConfig bcfg = bridge_->config();
  bcfg.max_speed_mps       = get_parameter("bridge.max_speed_mps").as_double();
  bcfg.max_steering_rad    =
    get_parameter("bridge.max_steering_deg").as_double() * M_PI / 180.0;
  bcfg.steering_sign_flip  = get_parameter("bridge.steering_sign_flip").as_bool();
  bcfg.steering_offset_rad =
    get_parameter("bridge.steering_offset_deg").as_double() * M_PI / 180.0;
  bcfg.brake_idle          = static_cast<int>(get_parameter("bridge.brake_idle").as_int());
  bcfg.brake_stop          = static_cast<int>(get_parameter("bridge.brake_stop").as_int());
  bcfg.stop_speed_threshold_mps =
    get_parameter("bridge.stop_speed_threshold_mps").as_double();
  bcfg.use_feedback_speed  = use_feedback_speed_;
  bridge_->set_config(bcfg);

  return result;
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::odom_callback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mutex_);
  latest_state_.x   = msg->pose.pose.position.x;
  latest_state_.y   = msg->pose.pose.position.y;
  latest_state_.yaw = quat_to_yaw(msg->pose.pose.orientation);
  latest_odom_twist_v_ = msg->twist.twist.linear.x;
  if (!use_feedback_speed_) {
    latest_state_.v = latest_odom_twist_v_;
  }
  latest_state_.stamp = msg->header.stamp;
  latest_state_.valid = true;
}

void MpcTrackingNode::path_callback(nav_msgs::msg::Path::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mutex_);
  latest_path_       = *msg;
  latest_path_stamp_ = now();
}

void MpcTrackingNode::speed_override_callback(std_msgs::msg::Float64::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lk(data_mutex_);
  target_speed_override_       = msg->data;
  target_speed_override_stamp_ = now();
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::control_step()
{
  const rclcpp::Time t_now = now();

  VehicleState         state;
  nav_msgs::msg::Path  path;
  rclcpp::Time         path_stamp;
  double               v_odom_local = 0.0;
  std::optional<double> override_speed;
  {
    std::lock_guard<std::mutex> lk(data_mutex_);
    state         = latest_state_;
    path          = latest_path_;
    path_stamp    = latest_path_stamp_;
    v_odom_local  = latest_odom_twist_v_;

    if (target_speed_override_) {
      const double age = (t_now - target_speed_override_stamp_).seconds();
      if (age <= speed_override_timeout_s_) {
        override_speed = target_speed_override_;
      } else {
        target_speed_override_.reset();
      }
    }
  }

  const double fb_age    = bridge_->feedback_age_seconds(t_now);
  const bool   fb_fresh  = std::isfinite(fb_age) && fb_age <= watchdog_feedback_timeout_s_;
  const double odom_age  = state.valid ?
    (t_now - state.stamp).seconds() : std::numeric_limits<double>::infinity();
  const double path_age  = (t_now - path_stamp).seconds();
  const double delta_cmd_last = controller_.last_steering();

  const char * status = "ok";
  Erp42Bridge::PublishedCommand pub;
  ControllerOutput out;
  double target_speed = 0.0;

  if (!state.valid) {
    status = "stop_no_state";
    pub = bridge_->publish_stop();
  } else if (odom_age > watchdog_odom_timeout_s_) {
    status = "stop_stale_odom";
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "Odometry stale (%.2fs). Stopping.", odom_age);
    pub = bridge_->publish_stop();
  } else if (path.poses.empty() || path_age > watchdog_path_timeout_s_) {
    status = "stop_stale_path";
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "Path stale or empty (poses=%zu age=%.2fs). Stopping.",
      path.poses.size(), path_age);
    pub = bridge_->publish_stop();
  } else if (respect_emergency_stop_ && bridge_->emergency_stop_active()) {
    status = "stop_estop";
    pub = bridge_->publish_stop();
  } else if (respect_manual_mode_ && bridge_->manual_mode_active()) {
    status = "manual";
  } else {
    if (use_feedback_speed_ && fb_fresh) {
      state.v = bridge_->measured_speed_mps(state.v);
    }
    if (fb_fresh) {
      state.delta_actual       = bridge_->measured_steering_model_frame(0.0);
      state.delta_actual_valid = true;
    } else {
      state.delta_actual_valid = false;
    }

    if (publish_tf_) broadcast_tf(state);

    out = controller_.compute(state, path);

    if (!out.ok) {
      status = "stop_solve_failed";
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "MPCC solve failed or path unusable. Stopping.");
      pub = bridge_->publish_stop();
    } else {
      target_speed = out.target_speed_mps;
      if (override_speed) {
        target_speed = std::min(target_speed, std::max(0.0, *override_speed));
      }
      pub = bridge_->publish_command(target_speed, out.steering_rad);
      publish_predicted_path(out, state);
      publish_reference_marker(out, state);
    }
  }

  RCLCPP_DEBUG(get_logger(),
    "[%s] cte=%.3f epsi=%.3f δ_cmd=%.4f δ_a=%.4f v_tgt=%.2f v_s=%.2f v=%.2f "
    "κ=%.3f v_cap=%.2f ref_v=%.2f cost=%.3f",
    status, out.cte, out.epsi,
    out.steering_rad, out.delta_actual_used,
    target_speed, out.virtual_speed_mps, state.v,
    out.curvature_max, out.v_cap, out.ref_v_effective, out.cost);

  if (logging_enabled_ && csv_file_.is_open()) {
    write_csv_row(t_now, status, state, v_odom_local,
                  fb_age, odom_age, path_age,
                  delta_cmd_last, out, pub, override_speed);
  }
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::broadcast_tf(const VehicleState & state)
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp    = now();
  tf.header.frame_id = map_frame_;
  tf.child_frame_id  = base_frame_;
  tf.transform.translation.x = state.x;
  tf.transform.translation.y = state.y;
  tf.transform.translation.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, state.yaw);
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();
  tf_broadcaster_->sendTransform(tf);
}

void MpcTrackingNode::publish_predicted_path(
  const ControllerOutput & out, const VehicleState & /*state*/)
{
  nav_msgs::msg::Path msg;
  msg.header.frame_id = base_frame_;
  msg.header.stamp    = now();
  const std::size_t n = std::min(out.pred_x_vehicle.size(), out.pred_y_vehicle.size());
  msg.poses.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = msg.header;
    ps.pose.position.x = out.pred_x_vehicle[i];
    ps.pose.position.y = out.pred_y_vehicle[i];
    ps.pose.orientation.w = 1.0;
    msg.poses.push_back(ps);
  }
  predicted_pub_->publish(msg);
}

void MpcTrackingNode::publish_reference_marker(
  const ControllerOutput & out, const VehicleState & /*state*/)
{
  if (out.coeffs.size() < 2) return;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = base_frame_;
  m.header.stamp    = now();
  m.ns              = "mpc_tracking";
  m.id              = 0;
  m.type            = visualization_msgs::msg::Marker::LINE_STRIP;
  m.action          = visualization_msgs::msg::Marker::ADD;
  m.scale.x         = 0.05;
  m.color.g         = 1.0;
  m.color.a         = 1.0;
  m.pose.orientation.w = 1.0;

  const double step  = 0.25;
  const double x_max = controller_.config().max_polyfit_distance;
  for (double x = 0.0; x <= x_max; x += step) {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = MpcSolver::polyeval(out.coeffs, x);
    p.z = 0.0;
    m.points.push_back(p);
  }
  reference_marker_pub_->publish(m);
}

// ---------------------------------------------------------------------------
void MpcTrackingNode::write_csv_row(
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
  const std::optional<double> & override_speed)
{
  const double v_fb        = bridge_->measured_speed_mps(0.0);
  const double delta_fb_hw = bridge_->measured_steering_rad(0.0);

  const auto coeff = [&](Eigen::Index i) -> double {
    return (i < out.coeffs.size()) ? out.coeffs[i] : 0.0;
  };

  csv_file_ << std::setprecision(8)
            << t_now.seconds()           << ','
            << status                    << ','
            << state.x                   << ',' << state.y   << ',' << state.yaw << ','
            << state.v                   << ',' << v_odom    << ',' << v_fb       << ','
            << delta_fb_hw               << ',' << out.delta_actual_used << ','
            << (state.delta_actual_valid ? 1 : 0) << ',' << delta_cmd_last << ','
            << out.cte                   << ',' << out.epsi  << ','
            << coeff(0)                  << ',' << coeff(1)  << ','
            << coeff(2)                  << ',' << coeff(3)  << ','
            << out.curvature_max         << ',' << out.v_cap << ','
            << out.ref_v_effective       << ','
            << out.target_speed_mps      << ',' << out.virtual_speed_mps << ','
            << out.steering_rad          << ','
            << out.cost                  << ',' << (out.ok ? 1 : 0) << ','
            << pub.speed_mps             << ',' << pub.steering_rad << ','
            << pub.brake                 << ',' << (pub.published ? 1 : 0) << ','
            << (override_speed ? *override_speed : 0.0) << ','
            << (override_speed ? 1 : 0) << ','
            << fb_age                    << ',' << odom_age  << ',' << path_age  << ','
            << (bridge_->emergency_stop_active() ? 1 : 0) << ','
            << (bridge_->manual_mode_active()    ? 1 : 0)
            << '\n';

  if (++logging_rows_since_flush_ >= logging_flush_every_) {
    csv_file_.flush();
    logging_rows_since_flush_ = 0;
  }
}

}  // namespace mpc_tracking
