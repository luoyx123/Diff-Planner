#include "tracking_manage/TrackingManager.h"

#include <geometry_msgs/msg/point.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <trajectory_generation_msgs/msg/reverse_condition.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>

namespace {

double yawFromQuat(const geometry_msgs::msg::Quaternion &q) {
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

void TrackingManager::init(const rclcpp::Node::SharedPtr &node) {
  node_ = node;

  const std::string platform = node_->declare_parameter("tracking/platform", std::string("mbot"));
  platform_type_ = (platform == "sentry") ? PlatformType::SENTRY : PlatformType::MBOT;

  odom_topic_sim_ = node_->declare_parameter("tracking/odom_topic_sim", std::string("/mbot/ground_truth/odom"));
  odom_topic_real_ = node_->declare_parameter("tracking/odom_topic_real", std::string("/odometry_imu"));
  cmd_topic_ = node_->declare_parameter("tracking/cmd_topic", std::string("/mbot/diff_drive_controller/cmd_vel_unstamped"));
  sentry_cmd_topic_ = node_->declare_parameter("tracking/sentry_cmd_topic", std::string("/sentry_des_speed"));
  ref_traj_vis_topic_ = node_->declare_parameter("tracking/ref_traj_vis_topic", std::string("tracking/ref_traj_vis"));
  opt_traj_vis_topic_ = node_->declare_parameter("tracking/opt_traj_vis_topic", std::string("tracking/opt_traj_vis"));
  reverse_debug_topic_ = node_->declare_parameter("tracking/reverse_debug_topic", std::string("/reverse_condition"));
  recovery_cmd_topic_ = node_->declare_parameter("tracking/recovery_cmd_topic", std::string("/planning/recovery_cmd_vel"));
  viz_frame_id_ = node_->declare_parameter("tracking/viz_frame_id", std::string("world"));
  publish_reverse_debug_ = node_->declare_parameter("tracking/publish_reverse_debug", true);
  reverse_debug_window_sec_ = node_->declare_parameter("tracking/reverse_debug_window_sec", 0.6);
  recovery_cmd_timeout_ = node_->declare_parameter("tracking/recovery_cmd_timeout", 0.3);

  odom_timeout_ = node_->declare_parameter("tracking/odom_timeout", 0.5);
  target_point_arrive_radius_ = node_->declare_parameter("target_point_arrive_radius", 0.15);
  cmd_angular_sign_ = node_->declare_parameter("tracking/cmd_angular_sign", 1.0);

  local_planner_ = std::make_unique<LocalPlanner>();
  local_planner_->init(node_);

  traj_sub_ = node_->create_subscription<traj_utils::msg::PolyTraj>(
      "planning/trajectory", 10,
      std::bind(&TrackingManager::rcvGlobalTrajectory, this, std::placeholders::_1));
  odom_sub_sim_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_sim_, 50, std::bind(&TrackingManager::rcvOdomSim, this, std::placeholders::_1));
  odom_sub_real_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_real_, 50, std::bind(&TrackingManager::rcvOdomReal, this, std::placeholders::_1));
  recovery_cmd_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
      recovery_cmd_topic_, 20, std::bind(&TrackingManager::rcvRecoveryCmd, this, std::placeholders::_1));

  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, 20);
  sentry_speed_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(sentry_cmd_topic_, 20);
  ref_traj_vis_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(ref_traj_vis_topic_, 10);
  opt_traj_vis_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(opt_traj_vis_topic_, 10);
  reverse_debug_pub_ = node_->create_publisher<trajectory_generation_msgs::msg::ReverseCondition>(reverse_debug_topic_, 10);

  control_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(local_planner_->dt),
      std::bind(&TrackingManager::controlLoop, this));

  RCLCPP_INFO(logger_, "[tracking_manage] init done, platform=%s, odom_sim=%s, odom_real=%s", platform.c_str(),
              odom_topic_sim_.c_str(), odom_topic_real_.c_str());
}

void TrackingManager::rcvGlobalTrajectory(const traj_utils::msg::PolyTraj::ConstSharedPtr &polytraj) {
  local_planner_->rcvGlobalTrajectory(polytraj);
}

void TrackingManager::rcvOdomSim(const nav_msgs::msg::Odometry::ConstSharedPtr &odom) {
  if (platform_type_ != PlatformType::MBOT) {
    return;
  }

  robot_pos_.x() = odom->pose.pose.position.x;
  robot_pos_.y() = odom->pose.pose.position.y;
  robot_pos_.z() = 0.0;
  robot_yaw_ = yawFromQuat(odom->pose.pose.orientation);
  robot_speed_ = std::hypot(odom->twist.twist.linear.x, odom->twist.twist.linear.y);
  robot_w_ = odom->twist.twist.angular.z;

  has_odom_ = true;
  last_odom_time_ = node_->now();
}

void TrackingManager::rcvOdomReal(const nav_msgs::msg::Odometry::ConstSharedPtr &odom) {
  if (platform_type_ != PlatformType::SENTRY) {
    return;
  }

  robot_pos_.x() = odom->pose.pose.position.x;
  robot_pos_.y() = odom->pose.pose.position.y;
  robot_pos_.z() = 0.0;
  robot_yaw_ = yawFromQuat(odom->pose.pose.orientation);
  robot_speed_ = std::hypot(odom->twist.twist.linear.x, odom->twist.twist.linear.y);
  robot_w_ = odom->twist.twist.angular.z;

  has_odom_ = true;
  last_odom_time_ = node_->now();
}

void TrackingManager::controlLoop() {
  const bool recovery_override_active =
      (node_->now() - last_recovery_cmd_time_).seconds() <= recovery_cmd_timeout_ &&
      (std::abs(latest_recovery_cmd_.linear.x) > 1e-4 || std::abs(latest_recovery_cmd_.angular.z) > 1e-4);
  if (!has_odom_) {
    publishZero();
    return;
  }

  if ((node_->now() - last_odom_time_).seconds() > odom_timeout_) {
    RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 1000, "[tracking_manage] odom timeout");
    publishZero();
    return;
  }

  if (!local_planner_->hasGlobalTrajectory()) {
    if (recovery_override_active) {
      publishCmdVel(latest_recovery_cmd_.linear.x, latest_recovery_cmd_.angular.z);
    } else {
      publishZero();
    }
    return;
  }

  const double elapsed = (node_->now() - local_planner_->start_tracking_time).seconds();
  local_planner_->getFightTrackingTraj(robot_pos_, elapsed, robot_yaw_);

  if (local_planner_->ref_trajectory.empty()) {
    publishZero();
    return;
  }

  publishTrackingVisualization();
  const double ref_speed_now = local_planner_->ref_speed.empty() ? 0.0 : local_planner_->ref_speed.front();
  publishReverseConditionDebug(ref_speed_now);

  if (recovery_override_active) {
    publishCmdVel(latest_recovery_cmd_.linear.x, latest_recovery_cmd_.angular.z);
    return;
  }

  const double target_dist = (local_planner_->targetPoint() - robot_pos_).norm();
  if (target_dist < target_point_arrive_radius_) {
    publishZero();
    return;
  }

  ocs2::vector_t state(state_dim);
  state << robot_pos_.x(), robot_pos_.y(), robot_speed_, robot_yaw_, robot_w_;

  const int ret = local_planner_->solveNMPC(state);
  if (ret == 0) {
    publishZero();
    publishTrackingVisualization();
    return;
  }

  Eigen::Vector4d predict;
  local_planner_->getNMPCPredictXU(predict);

  const double v_ctrl = predict(0);
  const double phi_ctrl = predict(1);
  const double acc_ctrl = predict(2);
  const double w_ctrl = predict(3);

  publishCmdVel(v_ctrl, w_ctrl * cmd_angular_sign_);
  publishSentryOptimalSpeed(phi_ctrl, robot_yaw_, v_ctrl, w_ctrl, acc_ctrl);
  publishTrackingVisualization();

  local_planner_->clearGlobalTrajectoryFlag();
}

void TrackingManager::rcvRecoveryCmd(const geometry_msgs::msg::Twist::ConstSharedPtr &msg) {
  latest_recovery_cmd_ = *msg;
  last_recovery_cmd_time_ = node_->now();
}

void TrackingManager::publishCmdVel(double linear, double angular) {
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear;
  cmd.angular.z = angular;
  cmd_vel_pub_->publish(cmd);
}

void TrackingManager::publishSentryOptimalSpeed(double phi, double yaw, double v, double w, double acc) {
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {phi, yaw, v, 0.0, w, acc};
  sentry_speed_pub_->publish(msg);
}

void TrackingManager::publishTrackingVisualization() {
  const auto now = node_->now();
  const std::string frame_id = viz_frame_id_.empty() ? std::string("world") : viz_frame_id_;

  visualization_msgs::msg::Marker ref_marker;
  ref_marker.header.stamp = now;
  ref_marker.header.frame_id = frame_id;
  ref_marker.ns = "tracking_ref";
  ref_marker.id = 0;
  ref_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  ref_marker.action = visualization_msgs::msg::Marker::ADD;
  ref_marker.pose.orientation.w = 1.0;
  ref_marker.scale.x = 0.05;
  ref_marker.color.r = 0.95f;
  ref_marker.color.g = 0.2f;
  ref_marker.color.b = 0.2f;
  ref_marker.color.a = 0.95f;

  ref_marker.points.reserve(local_planner_->ref_trajectory.size());
  for (const auto &p : local_planner_->ref_trajectory) {
    geometry_msgs::msg::Point pt;
    pt.x = p.x();
    pt.y = p.y();
    pt.z = 0.05;
    ref_marker.points.push_back(pt);
  }
  ref_traj_vis_pub_->publish(ref_marker);

  visualization_msgs::msg::Marker opt_marker;
  opt_marker.header.stamp = now;
  opt_marker.header.frame_id = frame_id;
  opt_marker.ns = "tracking_opt";
  opt_marker.id = 0;
  opt_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  opt_marker.action = visualization_msgs::msg::Marker::ADD;
  opt_marker.pose.orientation.w = 1.0;
  opt_marker.scale.x = 0.06;
  opt_marker.color.r = 0.15f;
  opt_marker.color.g = 0.95f;
  opt_marker.color.b = 0.25f;
  opt_marker.color.a = 0.98f;

  std::vector<ocs2::vector_t> state_deque;
  std::vector<ocs2::vector_t> input_deque;
  local_planner_->getNMPCPredictionDeque(state_deque, input_deque);

  if (state_deque.size() < 2) {
    opt_marker.action = visualization_msgs::msg::Marker::DELETE;
  } else {
    opt_marker.points.reserve(state_deque.size());
    for (const auto &x : state_deque) {
      geometry_msgs::msg::Point pt;
      pt.x = x(0);
      pt.y = x(1);
      pt.z = 0.06;
      opt_marker.points.push_back(pt);
    }
  }
  opt_traj_vis_pub_->publish(opt_marker);
}

void TrackingManager::publishReverseConditionDebug(double ref_speed_now) {
  if (!publish_reverse_debug_) {
    return;
  }

  const double now_s = node_->now().seconds();
  reverse_debug_samples_.push_front(DebugSample{now_s, std::abs(robot_speed_), std::abs(ref_speed_now), robot_pos_.head<2>()});

  const double keep_from = now_s - std::max(0.1, reverse_debug_window_sec_);
  while (!reverse_debug_samples_.empty() && reverse_debug_samples_.back().t < keep_from) {
    reverse_debug_samples_.pop_back();
  }

  if (reverse_debug_samples_.size() < 2) {
    return;
  }

  double max_speed = 0.0;
  double max_ref_speed = 0.0;
  double sum_speed = 0.0;
  double sum_ref_speed = 0.0;

  double min_x = reverse_debug_samples_.front().pos.x();
  double max_x = min_x;
  double min_y = reverse_debug_samples_.front().pos.y();
  double max_y = min_y;

  for (const auto &s : reverse_debug_samples_) {
    max_speed = std::max(max_speed, s.speed);
    max_ref_speed = std::max(max_ref_speed, s.ref_speed);
    sum_speed += s.speed;
    sum_ref_speed += s.ref_speed;

    min_x = std::min(min_x, s.pos.x());
    max_x = std::max(max_x, s.pos.x());
    min_y = std::min(min_y, s.pos.y());
    max_y = std::max(max_y, s.pos.y());
  }

  const double average_speed = sum_speed / static_cast<double>(reverse_debug_samples_.size());
  const double average_ref_speed = sum_ref_speed / static_cast<double>(reverse_debug_samples_.size());
  const double displacement = std::hypot(max_x - min_x, max_y - min_y);

  trajectory_generation_msgs::msg::ReverseCondition msg;
  msg.max_speed = max_speed;
  msg.average_speed = average_speed;
  msg.displacement = displacement;
  msg.max_ref_speed = max_ref_speed;
  msg.average_ref_speed = average_ref_speed;

  reverse_debug_pub_->publish(msg);
}

void TrackingManager::publishZero() {
  publishCmdVel(0.0, 0.0);
  publishSentryOptimalSpeed(robot_yaw_, robot_yaw_, 0.0, 0.0, 0.0);
}
