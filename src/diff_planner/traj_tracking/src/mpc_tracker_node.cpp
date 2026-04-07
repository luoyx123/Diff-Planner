#include "traj_tracking/mpc_tracker_node.h"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <ocs2_core/reference/TargetTrajectories.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <geometry_msgs/msg/point.hpp>

namespace
{

double normalizeAngle(double a)
{
  while (a > M_PI)
  {
    a -= 2.0 * M_PI;
  }
  while (a < -M_PI)
  {
    a += 2.0 * M_PI;
  }
  return a;
}

double unwrapAngleNear(double reference, double raw)
{
  return reference + normalizeAngle(raw - reference);
}

} // namespace

MpcTrackerNode::MpcTrackerNode() : Node("mpc_tracker")
{
  const std::string platform = declare_parameter("mpc/platform", std::string("mbot"));
  platform_type_ = (platform == "sentry") ? PlatformType::SENTRY : PlatformType::MBOT;
  const std::string odom_topic_sim = declare_parameter("mpc/odom_topic_sim", std::string("/mbot/ground_truth/odom"));
  const std::string odom_topic_real = declare_parameter("mpc/odom_topic_real", std::string("/odom"));

  control_dt_ = declare_parameter("mpc/control_dt", 0.05);
  horizon_ = declare_parameter("mpc/horizon", 15);
  time_forward_ = declare_parameter("mpc/time_forward", 0.1);
  max_preview_time_ = declare_parameter("mpc/max_preview_time", 2.0);

  odom_timeout_ = declare_parameter("mpc/odom_timeout", 0.5);
  traj_timeout_ = declare_parameter("mpc/traj_timeout", 0.5);
  min_ref_speed_heading_ = declare_parameter("mpc/min_ref_speed_for_heading", 0.15);

  projection_search_dt_ = declare_parameter("mpc/projection_search_dt", 0.05);
  projection_window_back_ = declare_parameter("mpc/projection_window_back", 0.5);
  projection_window_forward_ = declare_parameter("mpc/projection_window_forward", 3.0);
  projection_refine_iter_ = declare_parameter("mpc/projection_refine_iter", 8);

  replan_dist_threshold_ = declare_parameter("mpc/replan_dist_threshold", 1.0);
  replan_cooldown_ = declare_parameter("mpc/replan_cooldown", 0.2);
  stop_on_large_tracking_error_ = declare_parameter("mpc/stop_on_large_tracking_error", false);
  projection_lock_to_wall_time_ = declare_parameter("mpc/projection_lock_to_wall_time", false);
  const std::string replan_topic = declare_parameter("mpc/replan_topic", std::string("tracking/replan"));

  enable_callback_id_ = declare_parameter("mpc/enable_callback_id", true);
  callback_id_cmd_vel_ = declare_parameter("mpc/callback_id_cmd_vel", 13);
  callback_id_sentry_loop_ = declare_parameter("mpc/callback_id_sentry_loop", 6);
  cmd_angular_sign_ = declare_parameter("mpc/cmd_angular_sign", 1.0);
  const std::string callback_id_topic = declare_parameter("mpc/callback_id_topic", std::string("callback_id"));

  sentry_publish_cmd_vel_ = declare_parameter("mpc/sentry_publish_cmd_vel", false);
  sentry_use_abs_linear_speed_ = declare_parameter("mpc/sentry_use_abs_linear_speed", true);
  sentry_yaw_bias_ = declare_parameter("mpc/sentry_yaw_bias", M_PI);
  const std::string sentry_optimal_topic =
      declare_parameter("mpc/sentry_optimal_topic", std::string("sentry/optimal_speed"));

  yaw_dot_max_ = declare_parameter("mpc/yaw_dot_max", 2.0 * M_PI);
  yaw_ddot_max_ = declare_parameter("mpc/yaw_ddot_max", 5.0 * M_PI);
  yaw_dir_min_norm_ = declare_parameter("mpc/yaw_dir_min_norm", 0.1);
  const std::string yaw_strategy_str = declare_parameter("mpc/yaw_strategy", std::string("smooth_forward"));
  fight_reverse_switch_angle_ = declare_parameter("mpc/fight_reverse_switch_angle", M_PI_2);
  yaw_strategy_ = (yaw_strategy_str == "fight_reverse") ? YawStrategy::FIGHT_REVERSE : YawStrategy::SMOOTH_FORWARD;

  v_min_ = declare_parameter("mpc/v_min", -0.2);
  v_max_ = declare_parameter("mpc/v_max", 2.0);
  a_min_ = declare_parameter("mpc/a_min", -2.0);
  a_max_ = declare_parameter("mpc/a_max", 2.0);
  w_min_ = declare_parameter("mpc/w_min", -2.5);
  w_max_ = declare_parameter("mpc/w_max", 2.5);

  q_x_ = declare_parameter("mpc/q_x", 8.0);
  q_y_ = declare_parameter("mpc/q_y", 8.0);
  q_theta_ = declare_parameter("mpc/q_theta", 2.0);
  q_v_ = declare_parameter("mpc/q_v", 1.0);

  qn_x_ = declare_parameter("mpc/qn_x", 15.0);
  qn_y_ = declare_parameter("mpc/qn_y", 15.0);
  qn_theta_ = declare_parameter("mpc/qn_theta", 4.0);
  qn_v_ = declare_parameter("mpc/qn_v", 2.0);

  r_a_ = declare_parameter("mpc/r_a", 0.2);
  r_w_ = declare_parameter("mpc/r_w", 0.2);
  task_file_ = declare_parameter("mpc/task_file", std::string(""));
  debug_log_ = declare_parameter("mpc/debug_log", false);

  viz_frame_id_ = declare_parameter("mpc/viz_frame_id", std::string("world"));
  marker_scale_ = declare_parameter("mpc/marker_scale", 0.06);
  ref_color_r_ = declare_parameter("mpc/ref_color_r", 0.62);
  ref_color_g_ = declare_parameter("mpc/ref_color_g", 0.10);
  ref_color_b_ = declare_parameter("mpc/ref_color_b", 0.85);
  ref_color_a_ = declare_parameter("mpc/ref_color_a", 1.0);
  opt_color_r_ = declare_parameter("mpc/opt_color_r", 0.10);
  opt_color_g_ = declare_parameter("mpc/opt_color_g", 0.95);
  opt_color_b_ = declare_parameter("mpc/opt_color_b", 0.10);
  opt_color_a_ = declare_parameter("mpc/opt_color_a", 1.0);

  traj_sub_ = create_subscription<traj_utils::msg::PolyTraj>(
      "planning/trajectory", 10,
      std::bind(&MpcTrackerNode::polyTrajCallback, this, std::placeholders::_1));

  if (platform_type_ == PlatformType::MBOT)
  {
    odom_sub_sim_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_sim, 50,
        std::bind(&MpcTrackerNode::odomCallbackMbot, this, std::placeholders::_1));
    odom_sub_real_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_real, 50,
        std::bind(&MpcTrackerNode::odomCallbackMbot, this, std::placeholders::_1));
  }
  else
  {
    odom_sub_sim_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_sim, 100,
        std::bind(&MpcTrackerNode::odomCallbackSentry, this, std::placeholders::_1));
    odom_sub_real_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_real, 100,
        std::bind(&MpcTrackerNode::odomCallbackSentry, this, std::placeholders::_1));
  }

  cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
  replan_pub_ = create_publisher<std_msgs::msg::Empty>(replan_topic, 5);
  callback_id_pub_ = create_publisher<std_msgs::msg::Int64>(callback_id_topic, 10);
  sentry_optimal_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(sentry_optimal_topic, 10);
  ref_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("mpc/ref_marker", 10);
  opt_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("mpc/opt_marker", 10);
  ref_state_pub_ = create_publisher<traj_tracking::msg::RefState>("mpc/ref_state", 20);

  if (platform_type_ == PlatformType::MBOT)
  {
    timer_ = create_wall_timer(
        std::chrono::duration<double>(control_dt_), std::bind(&MpcTrackerNode::controlCallback, this));
  }

  ocs2_ready_ = initOcs2Backend();
  if (ocs2_ready_)
  {
    RCLCPP_INFO(get_logger(), "MPC tracker ready (OCS2), platform=%s, odom_sim=%s, odom_real=%s",
                platform.c_str(), odom_topic_sim.c_str(), odom_topic_real.c_str());
  }
  else
  {
    RCLCPP_ERROR(get_logger(), "OCS2 backend init failed, tracker will publish zero command");
  }
}

bool MpcTrackerNode::initOcs2Backend()
{
  try
  {
    if (task_file_.empty())
    {
      task_file_ = ament_index_cpp::get_package_share_directory("traj_tracking") + "/cfg/task.info";
    }

    ocs2_interface_.init(task_file_);
    ocs2_solver_ = std::make_shared<ocs2::SqpMpc>(
        ocs2_interface_.mpcSettings(),
        ocs2_interface_.sqpSettings(),
        ocs2_interface_.getOptimalControlProblem(),
        ocs2_interface_.getInitializer());
    ocs2_solution_ = std::make_unique<ocs2::PrimalSolution>();
    return true;
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(get_logger(), "[mpc_tracker] OCS2 init error: %s", e.what());
    return false;
  }
}

void MpcTrackerNode::polyTrajCallback(const traj_utils::msg::PolyTraj::SharedPtr msg)
{
  if (msg->order != 5)
  {
    RCLCPP_ERROR(get_logger(), "[mpc_tracker] Only support trajectory order=5");
    return;
  }
  if (msg->duration.size() * (msg->order + 1) != msg->coef_x.size())
  {
    RCLCPP_ERROR(get_logger(), "[mpc_tracker] Wrong trajectory coefficients");
    return;
  }

  const int piece_nums = static_cast<int>(msg->duration.size());
  std::vector<double> dura(piece_nums);
  std::vector<poly_traj::CoefficientMat> coeff(piece_nums);

  for (int i = 0; i < piece_nums; ++i)
  {
    const int i6 = i * 6;
    coeff[i].row(0) << msg->coef_x[i6 + 0], msg->coef_x[i6 + 1], msg->coef_x[i6 + 2],
        msg->coef_x[i6 + 3], msg->coef_x[i6 + 4], msg->coef_x[i6 + 5];
    coeff[i].row(1) << msg->coef_y[i6 + 0], msg->coef_y[i6 + 1], msg->coef_y[i6 + 2],
        msg->coef_y[i6 + 3], msg->coef_y[i6 + 4], msg->coef_y[i6 + 5];
    coeff[i].row(2) << msg->coef_z[i6 + 0], msg->coef_z[i6 + 1], msg->coef_z[i6 + 2],
        msg->coef_z[i6 + 3], msg->coef_z[i6 + 4], msg->coef_z[i6 + 5];
    dura[i] = msg->duration[i];
  }

  traj_ = std::make_shared<poly_traj::Trajectory>(dura, coeff);
  traj_start_time_ = rclcpp::Time(msg->start_time);
  traj_total_duration_ = traj_->getTotalDuration();
  last_traj_rx_time_ = now();
  has_traj_ = true;

  if (debug_log_)
  {
    RCLCPP_INFO(get_logger(), "[mpc_tracker] recv traj, duration=%.3f", traj_total_duration_);
  }
}

void MpcTrackerNode::odomCallbackMbot(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const auto &p = msg->pose.pose.position;
  const auto &q = msg->pose.pose.orientation;
  const auto &v = msg->twist.twist.linear;

  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  x_now_(0) = p.x;
  x_now_(1) = p.y;
  x_now_(2) = yaw;
  x_now_(3) = std::hypot(v.x, v.y);

  last_odom_time_ = now();
  has_odom_ = true;
}

void MpcTrackerNode::odomCallbackSentry(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const auto &p = msg->pose.pose.position;
  const auto &q = msg->pose.pose.orientation;

  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  x_now_(0) = p.x;
  x_now_(1) = p.y;
  if (!sentry_yaw_continuous_init_)
  {
    sentry_yaw_continuous_init_ = true;
    sentry_yaw_prev_raw_ = yaw;
    sentry_yaw_continuous_ = yaw;
  }
  else
  {
    sentry_yaw_continuous_ += normalizeAngle(yaw - sentry_yaw_prev_raw_);
    sentry_yaw_prev_raw_ = yaw;
  }

  sentry_robot_cur_yaw_ = normalizeAngle(sentry_yaw_continuous_);
  sentry_robot_add_yaw_ = sentry_yaw_continuous_ - sentry_robot_cur_yaw_;

  x_now_(2) = sentry_robot_cur_yaw_;

  const auto &tw = msg->twist.twist;
  x_now_(3) = sentry_use_abs_linear_speed_ ? std::fabs(tw.linear.x) : std::hypot(tw.linear.x, tw.linear.y);
  last_sentry_lidar_yaw_ = normalizeAngle(yaw + sentry_yaw_bias_);

  last_odom_time_ = now();
  has_odom_ = true;

  runControlOnce();
}

std::pair<double, double> MpcTrackerNode::calculateYaw(double t_cur, const Eigen::Vector3d &pos, double dt)
{
  std::pair<double, double> yaw_yawdot(0.0, 0.0);

  const double t_fw = std::clamp(t_cur + time_forward_, 0.0, traj_total_duration_);
  const Eigen::Vector3d dir = traj_->getPos(t_fw) - pos;

  double yaw_temp = last_yaw_;
  if (dir.head<2>().norm() > yaw_dir_min_norm_)
  {
    yaw_temp = std::atan2(dir.y(), dir.x());
  }

  double d_yaw = normalizeAngle(yaw_temp - last_yaw_);
  const double ydm = d_yaw >= 0.0 ? yaw_dot_max_ : -yaw_dot_max_;
  const double yddm = d_yaw >= 0.0 ? yaw_ddot_max_ : -yaw_ddot_max_;

  const double d_yaw_max =
      (std::fabs(last_yawdot_ + dt * yddm) <= std::fabs(ydm))
          ? (last_yawdot_ * dt + 0.5 * yddm * dt * dt)
          : (((dt - (ydm - last_yawdot_) / yddm) + dt) * (ydm - last_yawdot_) / 2.0);

  if (std::fabs(d_yaw) > std::fabs(d_yaw_max))
  {
    d_yaw = d_yaw_max;
  }

  const double yawdot = d_yaw / std::max(1e-3, dt);
  const double yaw = normalizeAngle(last_yaw_ + d_yaw);

  last_yaw_ = yaw;
  last_yawdot_ = yawdot;

  yaw_yawdot.first = yaw;
  yaw_yawdot.second = yawdot;
  return yaw_yawdot;
}

double MpcTrackerNode::findClosestTimeOnTraj(const Eigen::Vector2d &p_now, double t_hint, double &min_dist)
{
  double t_lo = 0.0;
  double t_hi = traj_total_duration_;

  if (projection_window_forward_ > 0.0)
  {
    t_lo = std::max(0.0, t_hint - projection_window_back_);
    t_hi = std::min(traj_total_duration_, t_hint + projection_window_forward_);
    if (t_hi < t_lo)
    {
      std::swap(t_lo, t_hi);
    }
  }

  const double dt = std::max(0.01, projection_search_dt_);
  double best_t = t_lo;
  double best_d2 = std::numeric_limits<double>::infinity();

  for (double t = t_lo; t <= t_hi + 1e-9; t += dt)
  {
    const Eigen::Vector3d p = traj_->getPos(t);
    const double d2 = (p.head<2>() - p_now).squaredNorm();
    if (d2 < best_d2)
    {
      best_d2 = d2;
      best_t = t;
    }
  }

  double a = std::max(t_lo, best_t - dt);
  double b = std::min(t_hi, best_t + dt);
  for (int i = 0; i < std::max(1, projection_refine_iter_); ++i)
  {
    const double m1 = a + (b - a) / 3.0;
    const double m2 = b - (b - a) / 3.0;

    const double d1 = (traj_->getPos(m1).head<2>() - p_now).squaredNorm();
    const double d2 = (traj_->getPos(m2).head<2>() - p_now).squaredNorm();
    if (d1 < d2)
    {
      b = m2;
    }
    else
    {
      a = m1;
    }
  }

  best_t = 0.5 * (a + b);
  best_d2 = (traj_->getPos(best_t).head<2>() - p_now).squaredNorm();
  min_dist = std::sqrt(std::max(0.0, best_d2));
  return best_t;
}

Eigen::Matrix<double, MpcTrackerNode::NU, 1> MpcTrackerNode::sampleRefInput(double t)
{
  Eigen::Matrix<double, NU, 1> ur;
  t = std::clamp(t, 0.0, traj_total_duration_);

  const Eigen::Vector3d vel = traj_->getVel(t);
  const Eigen::Vector3d acc = traj_->getAcc(t);

  const double v_norm = std::hypot(vel.x(), vel.y());
  double a_ref = 0.0;
  if (v_norm > 1e-3)
  {
    a_ref = (vel.x() * acc.x() + vel.y() * acc.y()) / v_norm;
  }

  ur(0) = std::clamp(a_ref, a_min_, a_max_);
  ur(1) = 0.0;
  return ur;
}

MpcTrackerNode::LinModel MpcTrackerNode::linearizeModel(const Eigen::Matrix<double, NX, 1> &xr,
                                                        const Eigen::Matrix<double, NU, 1> &ur) const
{
  LinModel lm;
  lm.A.setIdentity();
  lm.B.setZero();

  const double theta = xr(2);
  const double v = xr(3);

  lm.A(0, 2) = -control_dt_ * v * std::sin(theta);
  lm.A(0, 3) = control_dt_ * std::cos(theta);
  lm.A(1, 2) = control_dt_ * v * std::cos(theta);
  lm.A(1, 3) = control_dt_ * std::sin(theta);

  lm.B(2, 1) = control_dt_;
  lm.B(3, 0) = control_dt_;

  Eigen::Matrix<double, NX, 1> f;
  f(0) = xr(0) + control_dt_ * xr(3) * std::cos(xr(2));
  f(1) = xr(1) + control_dt_ * xr(3) * std::sin(xr(2));
  f(2) = xr(2) + control_dt_ * ur(1);
  f(3) = xr(3) + control_dt_ * ur(0);

  lm.c = f - lm.A * xr - lm.B * ur;
  return lm;
}

bool MpcTrackerNode::buildReferenceHorizon(const Eigen::Matrix<double, NX, 1> &x0, RefHorizon &ref)
{
  if (!traj_)
  {
    return false;
  }

  const double t_now = std::clamp((now() - traj_start_time_).seconds(), 0.0, traj_total_duration_);
  const double t_hint_raw = projection_lock_to_wall_time_
                                ? std::max(last_proj_time_, t_now)
                                : (last_proj_time_ > 0.0 ? last_proj_time_ : t_now);
  const double t_hint = std::clamp(t_hint_raw, 0.0, traj_total_duration_);

  double min_dist = std::numeric_limits<double>::infinity();
  const double t_start = findClosestTimeOnTraj(x0.head<2>(), t_hint, min_dist);
  last_proj_time_ = t_start;

  ref.t_start = t_start;
  ref.tracking_error = min_dist;
  ref.xrefs.resize(horizon_ + 1);
  ref.urefs.resize(horizon_);

  if (!yaw_initialized_)
  {
    yaw_initialized_ = true;
    last_yaw_ = x0(2);
    last_yawdot_ = 0.0;
  }

  const double t_cap = std::min(traj_total_duration_, t_start + std::max(max_preview_time_, control_dt_));
  std::vector<Eigen::Vector3d> pos_samples(horizon_ + 1);
  std::vector<Eigen::Vector3d> vel_samples(horizon_ + 1);
  std::vector<double> time_samples(horizon_ + 1);
  for (int k = 0; k <= horizon_; ++k)
  {
    const double tk = std::min(t_start + k * control_dt_, t_cap);
    time_samples[k] = tk;
    pos_samples[k] = traj_->getPos(tk);
    vel_samples[k] = traj_->getVel(tk);
  }

  if (yaw_strategy_ == YawStrategy::FIGHT_REVERSE)
  {
    std::vector<double> yaw_refs;
    std::vector<double> speed_refs;
    buildFightReverseYawProfile(vel_samples, x0(2), yaw_refs, speed_refs);

    for (int k = 0; k <= horizon_; ++k)
    {
      Eigen::Matrix<double, NX, 1> xr;
      xr(0) = pos_samples[k].x();
      xr(1) = pos_samples[k].y();
      xr(2) = yaw_refs[k];
      xr(3) = speed_refs[k];
      ref.xrefs[k] = xr;

      if (k < horizon_)
      {
        Eigen::Matrix<double, NU, 1> ur;
        const double dv = speed_refs[k + 1] - speed_refs[k];
        const double dyaw = normalizeAngle(yaw_refs[k + 1] - yaw_refs[k]);
        ur(0) = std::clamp(dv / std::max(1e-3, control_dt_), a_min_, a_max_);
        ur(1) = std::clamp(dyaw / std::max(1e-3, control_dt_), w_min_, w_max_);
        ref.urefs[k] = ur;
      }
    }
    return true;
  }

  for (int k = 0; k <= horizon_; ++k)
  {
    auto yaw_pair = calculateYaw(time_samples[k], pos_samples[k], control_dt_);

    Eigen::Matrix<double, NX, 1> xr;
    xr(0) = pos_samples[k].x();
    xr(1) = pos_samples[k].y();
    xr(2) = yaw_pair.first;
    xr(3) = std::hypot(vel_samples[k].x(), vel_samples[k].y());
    ref.xrefs[k] = xr;

    if (k < horizon_)
    {
      auto ur = sampleRefInput(time_samples[k]);
      ur(1) = std::clamp(yaw_pair.second, w_min_, w_max_);
      ref.urefs[k] = ur;
    }
  }

  return true;
}

void MpcTrackerNode::buildFightReverseYawProfile(const std::vector<Eigen::Vector3d> &vel_samples,
                                                 double robot_cur_yaw,
                                                 std::vector<double> &yaw_refs,
                                                 std::vector<double> &speed_refs) const
{
  const size_t n = vel_samples.size();
  yaw_refs.resize(n, robot_cur_yaw);
  speed_refs.resize(n, 0.0);
  if (n == 0)
  {
    return;
  }

  double speed_direction = 1.0;
  double last_phi = std::atan2(vel_samples[0].y(), vel_samples[0].x());

  for (size_t i = 0; i < n; ++i)
  {
    double phi = std::atan2(vel_samples[i].y(), vel_samples[i].x());
    if (i == 0)
    {
      phi = unwrapAngleNear(robot_cur_yaw, phi);
      if (robot_cur_yaw - phi > fight_reverse_switch_angle_)
      {
        yaw_refs[i] = phi + M_PI;
        speed_direction = -1.0;
      }
      else if (robot_cur_yaw - phi < -fight_reverse_switch_angle_)
      {
        yaw_refs[i] = phi - M_PI;
        speed_direction = -1.0;
      }
      else
      {
        yaw_refs[i] = phi;
        speed_direction = 1.0;
      }
    }
    else
    {
      phi = unwrapAngleNear(last_phi, phi);
      if (yaw_refs[i - 1] - phi > fight_reverse_switch_angle_)
      {
        yaw_refs[i] = phi + M_PI;
      }
      else if (yaw_refs[i - 1] - phi < -fight_reverse_switch_angle_)
      {
        yaw_refs[i] = phi - M_PI;
      }
      else
      {
        yaw_refs[i] = phi;
      }
    }

    speed_refs[i] = speed_direction * std::hypot(vel_samples[i].x(), vel_samples[i].y());
    last_phi = phi;
  }
}

Eigen::Matrix<double, MpcTrackerNode::NX, 1> MpcTrackerNode::internalToOcs2State(
    const Eigen::Matrix<double, NX, 1> &x_internal)
{
  Eigen::Matrix<double, NX, 1> x_ocs2;
  // Internal: [x, y, yaw, v], OCS2: [x, y, v, yaw]
  x_ocs2 << x_internal(0), x_internal(1), x_internal(3), x_internal(2);
  return x_ocs2;
}

Eigen::Matrix<double, MpcTrackerNode::NX, 1> MpcTrackerNode::ocs2ToInternalState(
  const ocs2::vector_t &x_ocs2)
{
  Eigen::Matrix<double, NX, 1> x_internal;
  // OCS2: [x, y, v, yaw], Internal: [x, y, yaw, v]
  x_internal << x_ocs2(0), x_ocs2(1), x_ocs2(3), x_ocs2(2);
  return x_internal;
}

void MpcTrackerNode::maybeTriggerReplan(double tracking_error)
{
  if (tracking_error <= replan_dist_threshold_)
  {
    return;
  }

  const auto t_now = now();
  if ((t_now - last_replan_pub_time_).seconds() < replan_cooldown_)
  {
    return;
  }

  std_msgs::msg::Empty msg;
  replan_pub_->publish(msg);
  last_replan_pub_time_ = t_now;

  RCLCPP_WARN(get_logger(), "[mpc_tracker] tracking error=%.3f > %.3f, request replan",
              tracking_error, replan_dist_threshold_);
}

void MpcTrackerNode::publishCmdMbot(double linear, double angular)
{
  if (enable_callback_id_)
  {
    std_msgs::msg::Int64 cb;
    cb.data = callback_id_cmd_vel_;
    callback_id_pub_->publish(cb);
  }

  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear;
  cmd.angular.z = cmd_angular_sign_ * angular;
  cmd_pub_->publish(cmd);
}

void MpcTrackerNode::publishCmdSentry(double linear,
                                      double angular,
                                      double acc,
                                      const Eigen::Matrix<double, NX, 1> &x0,
                                      const RefHorizon &ref)
{
  if (enable_callback_id_)
  {
    std_msgs::msg::Int64 cb;
    cb.data = callback_id_sentry_loop_;
    callback_id_pub_->publish(cb);
  }

  std_msgs::msg::Float64MultiArray sentry_cmd;
  sentry_cmd.data.resize(6);
  // Align with previous NMPC control layout: [phi_ctrl, lidar_yaw, v_ctrl, mode, w_ctrl, acc_ctrl]
  sentry_cmd.data[0] = (ref.xrefs.empty() ? x0(2) : ref.xrefs[0](2)) + sentry_robot_add_yaw_;
  sentry_cmd.data[1] = last_sentry_lidar_yaw_;
  sentry_cmd.data[2] = linear;
  sentry_cmd.data[3] = 0.0;
  sentry_cmd.data[4] = angular;
  sentry_cmd.data[5] = acc;
  sentry_optimal_pub_->publish(sentry_cmd);

  if (sentry_publish_cmd_vel_)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear;
    cmd.angular.z = cmd_angular_sign_ * angular;
    cmd_pub_->publish(cmd);
  }
}

void MpcTrackerNode::publishZeroCmd()
{
  u_prev_.setZero();

  if (platform_type_ == PlatformType::SENTRY)
  {
    RefHorizon ref;
    publishCmdSentry(0.0, 0.0, 0.0, x_now_, ref);
  }
  else
  {
    publishCmdMbot(0.0, 0.0);
  }
}

visualization_msgs::msg::Marker MpcTrackerNode::makeLineStripMarker(
    const std::string &ns,
    int id,
    const std::vector<Eigen::Matrix<double, NX, 1>> &states,
    double r,
    double g,
    double b,
    double a) const
{
  visualization_msgs::msg::Marker mk;
  mk.header.stamp = now();
  mk.header.frame_id = viz_frame_id_;
  mk.ns = ns;
  mk.id = id;
  mk.type = visualization_msgs::msg::Marker::LINE_STRIP;
  mk.action = visualization_msgs::msg::Marker::ADD;
  mk.pose.orientation.w = 1.0;
  mk.scale.x = std::max(0.005, marker_scale_);
  mk.color.r = static_cast<float>(r);
  mk.color.g = static_cast<float>(g);
  mk.color.b = static_cast<float>(b);
  mk.color.a = static_cast<float>(a);

  mk.points.reserve(states.size());
  for (const auto &s : states)
  {
    geometry_msgs::msg::Point p;
    p.x = s(0);
    p.y = s(1);
    p.z = 0.05;
    mk.points.push_back(p);
  }
  return mk;
}

void MpcTrackerNode::publishDebugViz(const RefHorizon &ref,
                                     const std::vector<Eigen::Matrix<double, NX, 1>> &opt_states,
                                     const Eigen::Matrix<double, NU, 1> &u0)
{
  if (ref.xrefs.empty())
  {
    return;
  }

  // Enforce same length for RViz comparison.
  std::vector<Eigen::Matrix<double, NX, 1>> opt_equal = ref.xrefs;
  const size_t n = std::min(opt_equal.size(), opt_states.size());
  for (size_t i = 0; i < n; ++i)
  {
    opt_equal[i] = opt_states[i];
  }

  auto ref_mk = makeLineStripMarker("mpc_ref", 0, ref.xrefs,
                                    ref_color_r_, ref_color_g_, ref_color_b_, ref_color_a_);
  auto opt_mk = makeLineStripMarker("mpc_opt", 1, opt_equal,
                                    opt_color_r_, opt_color_g_, opt_color_b_, opt_color_a_);
  ref_marker_pub_->publish(ref_mk);
  opt_marker_pub_->publish(opt_mk);

  traj_tracking::msg::RefState ref_msg;
  ref_msg.header.stamp = now();
  ref_msg.header.frame_id = viz_frame_id_;
  ref_msg.x = ref.xrefs[0](0);
  ref_msg.y = ref.xrefs[0](1);
  ref_msg.theta = ref.xrefs[0](2);
  ref_msg.v = ref.xrefs[0](3);
  ref_msg.a = ref.urefs.empty() ? 0.0 : ref.urefs[0](0);
  ref_msg.w = ref.urefs.empty() ? 0.0 : ref.urefs[0](1);
  ref_msg.mpc_a = u0(0);
  ref_msg.mpc_w = u0(1);
  ref_msg.t_start = ref.t_start;
  ref_msg.tracking_error = ref.tracking_error;
  ref_state_pub_->publish(ref_msg);
}

bool MpcTrackerNode::solveMpc(const std::vector<Eigen::Matrix<double, NX, 1>> &xrefs,
                              const std::vector<Eigen::Matrix<double, NU, 1>> &urefs,
                              const Eigen::Matrix<double, NX, 1> &x0,
                              Eigen::Matrix<double, NU, 1> &u0,
                              std::vector<Eigen::Matrix<double, NX, 1>> &opt_states)
{
  if (!ocs2_ready_ || !ocs2_solver_ || !ocs2_solution_)
  {
    return false;
  }

  const int N = std::min<int>(horizon_, static_cast<int>(xrefs.size()) - 1);
  if (N < 1 || static_cast<int>(urefs.size()) < N)
  {
    return false;
  }

  ocs2::scalar_array_t desired_time_trajectory;
  ocs2::vector_array_t desired_state_trajectory;
  ocs2::vector_array_t desired_input_trajectory;
  desired_time_trajectory.reserve(N + 1);
  desired_state_trajectory.reserve(N + 1);
  desired_input_trajectory.reserve(N + 1);

  for (int k = 0; k <= N; ++k)
  {
    desired_time_trajectory.push_back(k * control_dt_);
    desired_state_trajectory.emplace_back(internalToOcs2State(xrefs[k]));
    if (k < N)
    {
      desired_input_trajectory.emplace_back(urefs[k]);
    }
    else
    {
      desired_input_trajectory.emplace_back(Eigen::Vector2d::Zero());
    }
  }

  ocs2::TargetTrajectories target(
      desired_time_trajectory,
      desired_state_trajectory,
      desired_input_trajectory);
  ocs2_interface_.getReferenceManagerPtr()->setTargetTrajectories(target);
  ocs2_solver_->getSolverPtr()->setReferenceManager(ocs2_interface_.getReferenceManagerPtr());

  ocs2::SystemObservation observation;
  observation.time = 0.0;
  observation.state = internalToOcs2State(x0);

  if (!ocs2_solver_->run(observation.time, observation.state))
  {
    return false;
  }

  const ocs2::scalar_t final_time = observation.time + ocs2_solver_->settings().solutionTimeWindow_;
  ocs2_solver_->getSolverPtr()->getPrimalSolution(final_time, ocs2_solution_.get());

  if (ocs2_solution_->inputTrajectory_.empty())
  {
    return false;
  }

  u0(0) = std::clamp(ocs2_solution_->inputTrajectory_.front()(0), a_min_, a_max_);
  u0(1) = std::clamp(ocs2_solution_->inputTrajectory_.front()(1), w_min_, w_max_);

  opt_states.clear();
  opt_states.reserve(ocs2_solution_->stateTrajectory_.size());
  for (const auto &state : ocs2_solution_->stateTrajectory_)
  {
    opt_states.push_back(ocs2ToInternalState(state));
  }
  return true;
}

void MpcTrackerNode::runControlOnce()
{
  if (!ocs2_ready_)
  {
    publishZeroCmd();
    return;
  }

  if (!has_odom_ || !has_traj_)
  {
    publishZeroCmd();
    return;
  }

  const rclcpp::Time now_t = now();
  if ((now_t - last_odom_time_).seconds() > odom_timeout_)
  {
    publishZeroCmd();
    return;
  }
  if ((now_t - last_traj_rx_time_).seconds() > traj_timeout_)
  {
    publishZeroCmd();
    return;
  }

  Eigen::Matrix<double, NX, 1> x0 = x_now_;

  RefHorizon ref;
  if (!buildReferenceHorizon(x0, ref))
  {
    publishZeroCmd();
    return;
  }

  maybeTriggerReplan(ref.tracking_error);
  if (stop_on_large_tracking_error_ && ref.tracking_error > replan_dist_threshold_)
  {
    publishZeroCmd();
    return;
  }

  x0(2) = unwrapAngleNear(ref.xrefs[0](2), x0(2));

  Eigen::Matrix<double, NU, 1> u0;
  u0.setZero();
  std::vector<Eigen::Matrix<double, NX, 1>> opt_states;

  if (!solveMpc(ref.xrefs, ref.urefs, x0, u0, opt_states))
  {
    if (debug_log_)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "[mpc_tracker] OCS2 solve failed");
    }
    publishZeroCmd();
    return;
  }

  const double v_cmd = std::clamp(x0(3) + control_dt_ * u0(0), v_min_, v_max_);
  const double w_cmd = std::clamp(u0(1), w_min_, w_max_);
  u_prev_ = u0;

  if (debug_log_)
  {
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 500,
        "[mpc_tracker] t_start=%.2f e=%.2f | x=%.2f y=%.2f th=%.2f v=%.2f | v_cmd=%.2f w_cmd=%.2f",
        ref.t_start, ref.tracking_error, x0(0), x0(1), x0(2), x0(3), v_cmd, w_cmd);
  }

  publishDebugViz(ref, opt_states, u0);

  if (platform_type_ == PlatformType::SENTRY)
  {
    publishCmdSentry(v_cmd, w_cmd, u0(0), x0, ref);
  }
  else
  {
    publishCmdMbot(v_cmd, w_cmd);
  }
}

void MpcTrackerNode::controlCallback()
{
  runControlOnce();
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MpcTrackerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
