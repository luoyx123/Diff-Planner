#pragma once

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optimizer/poly_traj_utils.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int64.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <Eigen/Dense>

#include <memory>
#include <utility>
#include <vector>

class MpcTrackerNode final : public rclcpp::Node
{
public:
  MpcTrackerNode();

private:
  static constexpr int NX = 4;
  static constexpr int NU = 2;

  struct LinModel
  {
    Eigen::Matrix<double, NX, NX> A;
    Eigen::Matrix<double, NX, NU> B;
    Eigen::Matrix<double, NX, 1> c;
  };

  struct RefHorizon
  {
    std::vector<Eigen::Matrix<double, NX, 1>> xrefs;
    std::vector<Eigen::Matrix<double, NU, 1>> urefs;
    double t_start{0.0};
    double tracking_error{0.0};
  };

  enum class PlatformType
  {
    MBOT = 0,
    SENTRY = 1,
  };

  void polyTrajCallback(const traj_utils::msg::PolyTraj::SharedPtr msg);
  void odomCallbackMbot(const nav_msgs::msg::Odometry::SharedPtr msg);
  void odomCallbackSentry(const nav_msgs::msg::Odometry::SharedPtr msg);
  void controlCallback();
  void runControlOnce();

  bool buildReferenceHorizon(const Eigen::Matrix<double, NX, 1> &x0, RefHorizon &ref);
  double findClosestTimeOnTraj(const Eigen::Vector2d &p_now, double t_hint, double &min_dist);

  Eigen::Matrix<double, NU, 1> sampleRefInput(double t);
  LinModel linearizeModel(const Eigen::Matrix<double, NX, 1> &xr,
                          const Eigen::Matrix<double, NU, 1> &ur) const;

  std::pair<double, double> calculateYaw(double t_cur, const Eigen::Vector3d &pos, double dt);
  void maybeTriggerReplan(double tracking_error);
  void publishZeroCmd();
  void publishCmdMbot(double linear, double angular);
  void publishCmdSentry(double linear,
                        double angular,
                        double acc,
                        const Eigen::Matrix<double, NX, 1> &x0,
                        const RefHorizon &ref);
  void publishDebugViz(const RefHorizon &ref,
                       const std::vector<Eigen::Matrix<double, NX, 1>> &opt_states,
                       const Eigen::Matrix<double, NU, 1> &u0);
  visualization_msgs::msg::Marker makeLineStripMarker(
      const std::string &ns,
      int id,
      const std::vector<Eigen::Matrix<double, NX, 1>> &states,
      double r,
      double g,
      double b,
      double a) const;

#if HAS_OSQP_BACKEND
  bool solveMpc(const std::vector<Eigen::Matrix<double, NX, 1>> &xrefs,
                const std::vector<Eigen::Matrix<double, NU, 1>> &urefs,
                const Eigen::Matrix<double, NX, 1> &x0,
                Eigen::Matrix<double, NU, 1> &u0,
                std::vector<Eigen::Matrix<double, NX, 1>> &opt_states);
#endif

private:
  rclcpp::Subscription<traj_utils::msg::PolyTraj>::SharedPtr traj_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_sim_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_real_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr callback_id_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr sentry_optimal_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr ref_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr opt_marker_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ref_state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<poly_traj::Trajectory> traj_;
  bool has_traj_{false};
  bool has_odom_{false};

  rclcpp::Time traj_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_traj_rx_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_replan_pub_time_{0, 0, RCL_ROS_TIME};

  double traj_total_duration_{0.0};
  Eigen::Matrix<double, NX, 1> x_now_{Eigen::Matrix<double, NX, 1>::Zero()};

  double last_proj_time_{0.0};
  bool yaw_initialized_{false};
  double last_yaw_{0.0};
  double last_yawdot_{0.0};

  double control_dt_{0.05};
  int horizon_{15};
  double time_forward_{0.1};
  double max_preview_time_{2.0};

  double odom_timeout_{0.5};
  double traj_timeout_{0.5};
  double min_ref_speed_heading_{0.15};

  double projection_search_dt_{0.05};
  double projection_window_back_{0.5};
  double projection_window_forward_{3.0};
  int projection_refine_iter_{8};

  double replan_dist_threshold_{1.0};
  double replan_cooldown_{0.5};

  PlatformType platform_type_{PlatformType::MBOT};
  bool enable_callback_id_{true};
  int callback_id_cmd_vel_{13};
  int callback_id_sentry_loop_{6};
  double cmd_angular_sign_{1.0};

  bool sentry_publish_cmd_vel_{false};
  bool sentry_use_abs_linear_speed_{true};
  double sentry_yaw_bias_{M_PI};
  double last_sentry_lidar_yaw_{0.0};
  bool sentry_yaw_continuous_init_{false};
  double sentry_yaw_prev_raw_{0.0};
  double sentry_yaw_continuous_{0.0};
  double sentry_robot_add_yaw_{0.0};
  double sentry_robot_cur_yaw_{0.0};

  double yaw_dot_max_{2.0 * M_PI};
  double yaw_ddot_max_{5.0 * M_PI};
  double yaw_dir_min_norm_{0.1};

  double v_min_{-0.2};
  double v_max_{2.0};
  double a_min_{-2.0};
  double a_max_{2.0};
  double w_min_{-2.5};
  double w_max_{2.5};

  double q_x_{8.0};
  double q_y_{8.0};
  double q_theta_{2.0};
  double q_v_{1.0};

  double qn_x_{15.0};
  double qn_y_{15.0};
  double qn_theta_{4.0};
  double qn_v_{2.0};

  double r_a_{0.2};
  double r_w_{0.2};
  bool debug_log_{false};

  std::string viz_frame_id_{"world"};
  double marker_scale_{0.06};
  double ref_color_r_{0.62};
  double ref_color_g_{0.10};
  double ref_color_b_{0.85};
  double ref_color_a_{1.0};
  double opt_color_r_{0.10};
  double opt_color_g_{0.95};
  double opt_color_b_{0.10};
  double opt_color_a_{1.0};
};
