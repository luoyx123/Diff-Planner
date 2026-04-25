#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <optimizer/poly_traj_optimizer.h>
#include <plan_env/grid_map.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <traj_utils/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>
#include <traj_utils/msg/poly_traj.hpp>
#include <traj_utils/msg/minco_traj.hpp>
#include <trajectory_generation_msgs/msg/trajectory_poly.hpp>

using std::vector;

namespace diff_planner
{

  class DiffReplanFSM
  {
  public:
    DiffReplanFSM() {}
    ~DiffReplanFSM() {}

    void init(const rclcpp::Node::SharedPtr &nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };
    /* Anomaly Detection Parameters */
    Eigen::Vector3d last_local_target_pos_;
    double last_target_change_time_;
    int replan_fail_count_;
    static constexpr double TARGET_STUCK_THRESH = 0.3;  // Threshold for target movement below which it's considered "stuck"
    double TARGET_STUCK_TIME;                           // Default time threshold (seconds) for being considered stuck before reinitialization
    static constexpr int MAX_REPLAN_FAIL_COUNT = 10;    // Threshold for maximum optimization failure count
    /* planning utils */
    DiffPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::msg::DataDisp data_disp_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_, wpt_id_;
    double planning_horizen_;
    double emergency_time_;
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;
    bool enable_ground_height_measurement_;
    bool flag_escape_emergency_;
    bool need_hover_stop_;
    bool mondify_final_goal_;
    bool enable_stuck_detect_; // Whether to enable stuck detection
    bool enable_astar_debug_viz_{false};
    std::string global_frontend_mode_{"straight_first"};
    int global_frontend_astar_fallback_fail_count_{2};
    double global_frontend_astar_sample_dist_{0.8};
    bool enable_reverse_escape_{true};
    int reverse_escape_fail_threshold_{2};
    double reverse_escape_linear_vel_{-0.35};
    double reverse_escape_duration_s_{0.8};
    double reverse_escape_near_radius_{0.35};
    double escape_scan_radius_{1.0};
    double escape_max_height_delta_{0.08};
    double escape_cmd_speed_{1.0};
    double escape_cmd_kp_yaw_{1.5};
    double escape_cmd_max_w_{1.2};
    bool enable_external_replan_trigger_;
    std::string tracking_trajectory_topic_{"/global_trajectory"};
    double external_replan_min_interval_;
    double last_external_replan_time_{-1e9};

    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_, touch_goal_, mandatory_stop_;
    bool pending_replan_transition_{false};
    double pending_replan_deadline_{0.0};
    bool reverse_escape_active_{false};
    double reverse_escape_until_{0.0};
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d start_pt_, start_vel_, start_acc_;   // start state
    Eigen::Vector3d final_goal_;                             // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_; // local target state
    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_;     // odometry state
    double odom_yaw_{0.0};
    std::vector<Eigen::Vector3d> wps_;

    /* ROS utils */
    rclcpp::Node::SharedPtr node_;
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;
    rclcpp::Subscription<traj_utils::msg::MINCOTraj>::SharedPtr broadcast_ploytraj_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr mandatory_stop_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr external_replan_sub_;
    rclcpp::Publisher<traj_utils::msg::PolyTraj>::SharedPtr poly_traj_pub_;
    rclcpp::Publisher<trajectory_generation_msgs::msg::TrajectoryPoly>::SharedPtr tracking_poly_traj_pub_;
    rclcpp::Publisher<traj_utils::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<traj_utils::msg::MINCOTraj>::SharedPtr broadcast_ploytraj_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr ground_height_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr recovery_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr robot_in_inflation_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr robot_near_inflation_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reverse_escape_active_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr replan_fail_high_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr planning_debug_values_pub_;

    /* state machine functions */
    void execFSMCallback();
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    void printFSMExecState();
    std::pair<int, DiffReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();

    /* safety */
    void checkCollisionCallback();
    bool callEmergencyStop(Eigen::Vector3d stop_pos);

    /* local planning */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj);
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromLocalTraj(const int trial_times = 1);
    void publishPlanningDebugSignals();
    void handleReverseEscape();
    bool isRobotInInflation() const;
    bool isRobotNearInflation() const;
    bool computeEscapeCommand(double &linear_x, double &angular_z) const;
    bool findNearbyFreePlanningStart(const Eigen::Vector3d &raw_start,
                                     const Eigen::Vector3d &goal,
                                     Eigen::Vector3d &adjusted_start) const;
    bool planNextWaypointStraightInit(const Eigen::Vector3d &start_pt,
                                      const Eigen::Vector3d &start_vel,
                                      const Eigen::Vector3d &next_wp);
    bool planNextWaypointAstarInit(const Eigen::Vector3d &start_pt,
                                   const Eigen::Vector3d &start_vel,
                                   const Eigen::Vector3d &next_wp);

    /* global trajectory */
    void waypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void readGivenWpsAndPlan();
    bool planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan);
    bool mondifyInCollisionFinalGoal();
    void finishProcess();

    /* input-output */
    void mandatoryStopCallback(const std_msgs::msg::Empty::SharedPtr msg);
    void externalReplanCallback(const std_msgs::msg::Empty::SharedPtr msg);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
    void triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void RecvBroadcastMINCOTrajCallback(const traj_utils::msg::MINCOTraj::ConstSharedPtr &msg);
    void polyTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, traj_utils::msg::MINCOTraj &MINCO_msg);
    trajectory_generation_msgs::msg::TrajectoryPoly polyTraj2TrackingROSMsg() const;
    void publishTrajectoryMsgs();

    /* ground height measurement */
    bool measureGroundHeight(double &height);
    Eigen::Vector3d projectPointToLineSegment(const Eigen::Vector3d& a,
                                              const Eigen::Vector3d& b,
                                              const Eigen::Vector3d& p);
  };

} // namespace diff_planner

#endif
