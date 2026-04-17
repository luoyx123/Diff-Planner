#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <trajectory_generation_msgs/msg/reverse_condition.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <Eigen/Dense>

#include <deque>
#include <memory>

#include "tracking_manage/LocalPlanner.h"

class TrackingManager {
public:
  void init(const rclcpp::Node::SharedPtr &node);

private:
  enum class PlatformType { MBOT = 0, SENTRY = 1 };

  void rcvGlobalTrajectory(const traj_utils::msg::PolyTraj::ConstSharedPtr &polytraj);
  void rcvOdomSim(const nav_msgs::msg::Odometry::ConstSharedPtr &odom);
  void rcvOdomReal(const nav_msgs::msg::Odometry::ConstSharedPtr &odom);
  void controlLoop();

  void publishCmdVel(double linear, double angular);
  void publishSentryOptimalSpeed(double phi, double yaw, double v, double w, double acc);
  void publishTrackingVisualization();
  void publishReverseConditionDebug(double ref_speed_now);
  void publishZero();

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("TrackingManager")};

  std::unique_ptr<LocalPlanner> local_planner_;

  rclcpp::Subscription<traj_utils::msg::PolyTraj>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_sim_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_real_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr recovery_cmd_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr sentry_speed_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr ref_traj_vis_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr opt_traj_vis_pub_;
  rclcpp::Publisher<trajectory_generation_msgs::msg::ReverseCondition>::SharedPtr reverse_debug_pub_;

  rclcpp::TimerBase::SharedPtr control_timer_;

  PlatformType platform_type_{PlatformType::MBOT};
  std::string odom_topic_sim_;
  std::string odom_topic_real_;
  std::string cmd_topic_;
  std::string sentry_cmd_topic_;
  std::string ref_traj_vis_topic_;
  std::string opt_traj_vis_topic_;
  std::string reverse_debug_topic_;
  std::string recovery_cmd_topic_;
  std::string viz_frame_id_;

  bool publish_reverse_debug_{true};
  double reverse_debug_window_sec_{0.6};
  double recovery_cmd_timeout_{0.3};

  struct DebugSample {
    double t;
    double speed;
    double ref_speed;
    Eigen::Vector2d pos;
  };
  std::deque<DebugSample> reverse_debug_samples_;
  geometry_msgs::msg::Twist latest_recovery_cmd_;
  rclcpp::Time last_recovery_cmd_time_{0, 0, RCL_ROS_TIME};

  bool has_odom_{false};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  double odom_timeout_{0.5};
  double target_point_arrive_radius_{0.15};
  double cmd_angular_sign_{1.0};

  Eigen::Vector3d robot_pos_{Eigen::Vector3d::Zero()};
  double robot_yaw_{0.0};
  double robot_speed_{0.0};
  double robot_w_{0.0};

  void rcvRecoveryCmd(const geometry_msgs::msg::Twist::ConstSharedPtr &msg);
};
