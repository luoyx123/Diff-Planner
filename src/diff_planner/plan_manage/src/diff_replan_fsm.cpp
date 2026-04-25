
#include <plan_manage/diff_replan_fsm.h>

#include <chrono>
namespace diff_planner
{

  void DiffReplanFSM::init(const rclcpp::Node::SharedPtr &nh)
  {
    node_ = nh;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    flag_escape_emergency_ = true;
    mandatory_stop_ = false;

    /*  fsm param  */
    target_type_ = nh->declare_parameter("fsm/flight_type", -1);
    replan_thresh_ = nh->declare_parameter("fsm/thresh_replan_time", -1.0);
    planning_horizen_ = nh->declare_parameter("fsm/planning_horizon", -1.0);
    emergency_time_ = nh->declare_parameter("fsm/emergency_time", 1.0);
    flag_realworld_experiment_ = nh->declare_parameter("fsm/realworld_experiment", false);
    enable_fail_safe_ = nh->declare_parameter("fsm/fail_safe", true);
    enable_ground_height_measurement_ = nh->declare_parameter("fsm/ground_height_measurement", false);
    mondify_final_goal_ = nh->declare_parameter("fsm/mondify_final_goal", true);
    enable_stuck_detect_ = nh->declare_parameter("fsm/enable_stuck_detect", true);
    enable_astar_debug_viz_ = nh->declare_parameter("fsm/enable_astar_debug_viz", false);
    global_frontend_mode_ = nh->declare_parameter("fsm/global_frontend_mode", std::string("straight_first"));
    global_frontend_astar_fallback_fail_count_ =
        nh->declare_parameter("fsm/global_frontend_astar_fallback_fail_count", 2);
    global_frontend_astar_sample_dist_ =
        nh->declare_parameter("fsm/global_frontend_astar_sample_dist", 0.8);
    enable_reverse_escape_ = nh->declare_parameter("fsm/enable_reverse_escape", true);
    reverse_escape_fail_threshold_ = nh->declare_parameter("fsm/reverse_escape_fail_threshold", 2);
    reverse_escape_linear_vel_ = nh->declare_parameter("fsm/reverse_escape_linear_vel", -0.35);
    reverse_escape_duration_s_ = nh->declare_parameter("fsm/reverse_escape_duration_s", 0.8);
    reverse_escape_near_radius_ = nh->declare_parameter("fsm/reverse_escape_near_radius", 0.35);
    escape_scan_radius_ = nh->declare_parameter("fsm/escape_scan_radius", 1.0);
    escape_max_height_delta_ = nh->declare_parameter("fsm/escape_max_height_delta", 0.08);
    escape_cmd_speed_ = nh->declare_parameter("fsm/escape_cmd_speed", 1.0);
    escape_cmd_kp_yaw_ = nh->declare_parameter("fsm/escape_cmd_kp_yaw", 1.5);
    escape_cmd_max_w_ = nh->declare_parameter("fsm/escape_cmd_max_w", 1.2);
    enable_external_replan_trigger_ = nh->declare_parameter("fsm/enable_external_replan_trigger", true);
    external_replan_min_interval_ = nh->declare_parameter("fsm/external_replan_min_interval", 0.2);
    const std::string external_replan_topic = nh->declare_parameter("fsm/external_replan_topic", std::string("/tracking/replan"));
    tracking_trajectory_topic_ =
        nh->declare_parameter("fsm/tracking_trajectory_topic", std::string("/global_trajectory"));

    waypoint_num_ = nh->declare_parameter("fsm/waypoint_num", -1);
    constexpr int kMaxWaypoints = 50;
    if (waypoint_num_ < 0)
    {
      waypoint_num_ = 0;
    }
    else if (waypoint_num_ > kMaxWaypoints)
    {
      RCLCPP_WARN(node_->get_logger(), "fsm/waypoint_num=%d exceeds max %d, clamped.", waypoint_num_, kMaxWaypoints);
      waypoint_num_ = kMaxWaypoints;
    }
    for (int i = 0; i < waypoint_num_; i++)
    {
      waypoints_[i][0] = nh->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      waypoints_[i][1] = nh->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      waypoints_[i][2] = nh->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);
    }


    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(nh));
    planner_manager_.reset(new DiffPlannerManager);
    planner_manager_->initPlanModules(nh, visualization_);

    have_trigger_ = !flag_realworld_experiment_;
    no_replan_thresh_ = 0.5 * emergency_time_ * planner_manager_->pp_.max_vel_;

    /* initialize  Anomaly Detection Parameters */
    last_local_target_pos_.setZero();
    last_target_change_time_ = node_->now().seconds();
    replan_fail_count_ = 0;
    TARGET_STUCK_TIME = 1.5 * planning_horizen_ / planner_manager_->pp_.max_vel_;
    need_hover_stop_ = false;

    /* callback */
    exec_timer_ = nh->create_wall_timer(std::chrono::duration<double>(0.01), std::bind(&DiffReplanFSM::execFSMCallback, this));
    safety_timer_ = nh->create_wall_timer(std::chrono::duration<double>(0.05), std::bind(&DiffReplanFSM::checkCollisionCallback, this));

    odom_sub_ = nh->create_subscription<nav_msgs::msg::Odometry>("odom_world", 1, std::bind(&DiffReplanFSM::odometryCallback, this, std::placeholders::_1));
    mandatory_stop_sub_ = nh->create_subscription<std_msgs::msg::Empty>("mandatory_stop", 1, std::bind(&DiffReplanFSM::mandatoryStopCallback, this, std::placeholders::_1));
    if (enable_external_replan_trigger_)
    {
      external_replan_sub_ = nh->create_subscription<std_msgs::msg::Empty>(
          external_replan_topic, 10, std::bind(&DiffReplanFSM::externalReplanCallback, this, std::placeholders::_1));
      RCLCPP_INFO(node_->get_logger(), "External replan trigger enabled: topic=%s", external_replan_topic.c_str());
    }

    /* Use MINCO trajectory to minimize the message size in wireless communication */
    broadcast_ploytraj_pub_ = nh->create_publisher<traj_utils::msg::MINCOTraj>("planning/broadcast_traj_send", 10);
    broadcast_ploytraj_sub_ = nh->create_subscription<traj_utils::msg::MINCOTraj>(
      "planning/broadcast_traj_recv", 100, std::bind(&DiffReplanFSM::RecvBroadcastMINCOTrajCallback, this, std::placeholders::_1));

    poly_traj_pub_ = nh->create_publisher<traj_utils::msg::PolyTraj>("planning/trajectory", 10);
    tracking_poly_traj_pub_ =
        nh->create_publisher<trajectory_generation_msgs::msg::TrajectoryPoly>(tracking_trajectory_topic_, 10);
    data_disp_pub_ = nh->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);
    heartbeat_pub_ = nh->create_publisher<std_msgs::msg::Empty>("planning/heartbeat", 10);
    ground_height_pub_ = nh->create_publisher<std_msgs::msg::Float64>("/ground_height_measurement", 10);
    recovery_cmd_pub_ = nh->create_publisher<geometry_msgs::msg::Twist>("/planning/recovery_cmd_vel", 10);
    robot_in_inflation_pub_ = nh->create_publisher<std_msgs::msg::Bool>("/planning/debug/robot_in_inflation", 10);
    robot_near_inflation_pub_ = nh->create_publisher<std_msgs::msg::Bool>("/planning/debug/robot_near_inflation", 10);
    reverse_escape_active_pub_ = nh->create_publisher<std_msgs::msg::Bool>("/planning/debug/reverse_escape_active", 10);
    replan_fail_high_pub_ = nh->create_publisher<std_msgs::msg::Bool>("/planning/debug/replan_fail_high", 10);
    planning_debug_values_pub_ = nh->create_publisher<std_msgs::msg::Float64MultiArray>("/planning/debug/values", 10);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
        waypoint_sub_ = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/goal", 1, std::bind(&DiffReplanFSM::waypointCallback, this, std::placeholders::_1));
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
        trigger_sub_ = nh->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/traj_start_trigger", 1, std::bind(&DiffReplanFSM::triggerCallback, this, std::placeholders::_1));

      RCLCPP_INFO(node_->get_logger(), "Wait for 2 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 2000)
      {
        rclcpp::spin_some(node_);
        rclcpp::sleep_for(std::chrono::milliseconds(1));
      }

      readGivenWpsAndPlan();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void DiffReplanFSM::execFSMCallback()
  {
    exec_timer_->cancel(); // To avoid blockage
    std_msgs::msg::Empty heartbeat_msg;
    heartbeat_pub_->publish(heartbeat_msg);
    publishPlanningDebugSignals();
    handleReverseEscape();

    if (pending_replan_transition_)
    {
      if (exec_state_ == EXEC_TRAJ)
      {
        pending_replan_transition_ = false;
        changeFSMExecState(REPLAN_TRAJ, "TRIG_WAIT");
      }
      else if (node_->now().seconds() > pending_replan_deadline_)
      {
        pending_replan_transition_ = false;
        RCLCPP_WARN(node_->get_logger(), "Timeout waiting for state to change to EXEC_TRAJ.");
      }
    }

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 500)
    {
      fsm_num = 0;
      printFSMExecState();
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return; // return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return; // return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm or single drone with drone_id = 0
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (!mondify_final_goal_ && planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
        {
          RCLCPP_WARN(node_->get_logger(), "Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            replan_fail_count_ = 0;
            changeFSMExecState(EXEC_TRAJ, "FSM");
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(), "Failed to generate the first trajectory, keep trying");
            replan_fail_count_++;
            changeFSMExecState(SEQUENTIAL_START, "FSM"); // "changeFSMExecState" must be called each time planned
          }
        }
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      if (!mondify_final_goal_ && planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
      {
        RCLCPP_WARN(node_->get_logger(), "Final goal in obstacle, unsafe. Emergency stop.");
        need_hover_stop_ = true;
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
      }
      else
      {
        bool success = planFromGlobalTraj(10); // zx-todo
        if (success)
        {
          replan_fail_count_ = 0;
          changeFSMExecState(EXEC_TRAJ, "FSM");
          flag_escape_emergency_ = true;
        }
        else
        {
          replan_fail_count_++;
          changeFSMExecState(GEN_NEW_TRAJ, "FSM"); // "changeFSMExecState" must be called each time planned
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromLocalTraj(1))
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->traj_.local_traj;
      double t_cur = node_->now().seconds() - info->start_time;
      t_cur = min(info->duration, t_cur);
      Eigen::Vector3d pos = info->traj.getPos(t_cur);
      bool touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);

      const PtsChk_t *chk_ptr = &planner_manager_->traj_.local_traj.pts_chk;
      bool close_to_current_traj_end = (chk_ptr->size() >= 1 && chk_ptr->back().size() >= 1) ? chk_ptr->back().back().first - t_cur < emergency_time_ : 0; // In case of empty vector

      if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
      {
        if (!mondify_final_goal_)
        {
          RCLCPP_WARN(node_->get_logger(), "Final goal in obstacle, unsafe. Emergency stop.");
          need_hover_stop_ = true;
          flag_escape_emergency_ = true;
          changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
        }
        else if (mondifyInCollisionFinalGoal())
        {
          RCLCPP_WARN(node_->get_logger(), "Successfully modified final_goal in EXEC_TRAJ !!!");
          changeFSMExecState(REPLAN_TRAJ, "mondify_FSM");
        }
      }
      else if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
               (wpt_id_ < waypoint_num_ - 1) &&
               (final_goal_ - pos).norm() < no_replan_thresh_) // case 2: assign the next waypoint
      {
        wpt_id_++;
        planNextWaypoint(wps_[wpt_id_], true);
      }
      else if ((t_cur > info->duration - 1e-2) && touch_the_goal) // case 3: the final waypoint reached
      {
        have_target_ = false;
        have_trigger_ = false;
        if (target_type_ == TARGET_TYPE::PRESET_TARGET)
        {
          // prepare for next round
          wpt_id_ = 0;
          planNextWaypoint(wps_[wpt_id_], true);
        }

        /* The navigation task completed */
        changeFSMExecState(WAIT_TARGET, "FSM");
      }
      else if (t_cur > replan_thresh_ || (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      // RCLCPP_ERROR(node_->get_logger(), "AAAA");
      if (enable_stuck_detect_)
      {
        /* Avoid getting stuck wandering around large obstacles */
        static bool baseline_initialized = false;
        if (touch_the_goal)
        {
          static double last_proj_len = 0.0;
          static Eigen::Vector3d baseline_origin = odom_pos_;
          static Eigen::Vector3d last_goal_when_baseline = final_goal_;
          if (!baseline_initialized || (last_goal_when_baseline - final_goal_).norm() > 0.1)
          {
            baseline_origin = odom_pos_;
            last_goal_when_baseline = final_goal_;
            last_proj_len = 0.0;
            baseline_initialized = true;
          }
          Eigen::Vector3d cur_pos = odom_pos_;
          Eigen::Vector3d global2cur = cur_pos - baseline_origin;
          Eigen::Vector3d proj_pos = projectPointToLineSegment(baseline_origin, final_goal_, cur_pos);
          double proj_len = (proj_pos - baseline_origin).norm();
          if (proj_len - last_proj_len < TARGET_STUCK_THRESH)
          {
            if (node_->now().seconds() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              RCLCPP_WARN(node_->get_logger(), "Drone stuck! Obstacle too large and near final goal. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_proj_len = proj_len;
            last_target_change_time_ = node_->now().seconds();
          }

          if (global2cur.norm() > planning_horizen_ * M_SQRT2)
          {
            RCLCPP_WARN(node_->get_logger(), "Drone stuck! The drone flew too far out of its way . Emergency stop.");
            need_hover_stop_ = true;
            flag_escape_emergency_ = true;
            changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
          }
        }
        else
        {
          baseline_initialized = false;
          if ((local_target_pt_ - last_local_target_pos_).norm() < TARGET_STUCK_THRESH)
          {
            if (node_->now().seconds() - last_target_change_time_ > TARGET_STUCK_TIME)
            {
              RCLCPP_WARN(node_->get_logger(), "Drone stuck! Obstacle too large. Emergency stop.");
              need_hover_stop_ = true;
              flag_escape_emergency_ = true;
              changeFSMExecState(EMERGENCY_STOP, "STUCK_DETECT");
            }
          }
          else
          {
            last_local_target_pos_ = local_target_pt_;
            last_target_change_time_ = node_->now().seconds();
          }
        }
      }
      break;
    }

    case EMERGENCY_STOP:
    {
      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          last_target_change_time_ = node_->now().seconds();
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        }
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(), "Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point !!!");
          need_hover_stop_ = false;
          have_target_ = false;
          have_trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT"); 
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }
    finishProcess();
    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    exec_timer_->reset();
  }
  void DiffReplanFSM::finishProcess()
  {
    if (replan_fail_count_ > MAX_REPLAN_FAIL_COUNT)
    {
      RCLCPP_WARN(node_->get_logger(), "replan fail too much. Emergency stop.");
      replan_fail_count_ = 0; 
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
    }
  }

  bool DiffReplanFSM::isRobotInInflation() const
  {
    return planner_manager_ && planner_manager_->grid_map_ &&
           planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) != 0;
  }

  bool DiffReplanFSM::isRobotNearInflation() const
  {
    if (!planner_manager_ || !planner_manager_->grid_map_)
    {
      return false;
    }
    const double r = std::max(planner_manager_->grid_map_->getResolution() * 2.0, reverse_escape_near_radius_);
    constexpr int kSamples = 8;
    for (int i = 0; i < kSamples; ++i)
    {
      const double ang = 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(kSamples);
      Eigen::Vector3d q = odom_pos_;
      q.x() += r * std::cos(ang);
      q.y() += r * std::sin(ang);
      if (planner_manager_->grid_map_->getInflateOccupancy(q) != 0)
      {
        return true;
      }
    }
    return false;
  }

  bool DiffReplanFSM::computeEscapeCommand(double &linear_x, double &angular_z) const
  {
    linear_x = reverse_escape_linear_vel_;
    angular_z = 0.0;
    if (!planner_manager_ || !planner_manager_->grid_map_)
    {
      return false;
    }

    const double current_z = planner_manager_->grid_map_->getNearestKnownElevation(odom_pos_.x(), odom_pos_.y(), 0.5);
    double best_score = -1e18;
    double best_heading = odom_yaw_ + M_PI;
    bool found = false;

    for (int k = 0; k < 24; ++k)
    {
      const double heading = odom_yaw_ + (2.0 * M_PI * static_cast<double>(k)) / 24.0;
      Eigen::Vector3d q = odom_pos_;
      q.x() += escape_scan_radius_ * std::cos(heading);
      q.y() += escape_scan_radius_ * std::sin(heading);
      q.z() = 0.0;

      const int occ = planner_manager_->grid_map_->getInflateOccupancy(q);
      const double qz = planner_manager_->grid_map_->getNearestKnownElevation(q.x(), q.y(), 0.5);
      if (qz == UNKNOWN_HEIGHT)
      {
        continue;
      }
      if (current_z != UNKNOWN_HEIGHT && std::abs(qz - current_z) > escape_max_height_delta_)
      {
        continue;
      }

      double score = 0.0;
      score -= static_cast<double>(occ > 0) * 5.0;
      score -= 0.5 * std::abs(qz - current_z);

      for (double s = 0.2; s <= escape_scan_radius_; s += 0.2)
      {
        Eigen::Vector3d mid = odom_pos_;
        mid.x() += s * std::cos(heading);
        mid.y() += s * std::sin(heading);
        mid.z() = 0.0;
        if (planner_manager_->grid_map_->getInflateOccupancy(mid) != 0)
        {
          score -= 2.0;
        }
      }

      if (!found || score > best_score)
      {
        best_score = score;
        best_heading = heading;
        found = true;
      }
    }

    if (!found)
    {
      return false;
    }

    const double heading_err = std::atan2(std::sin(best_heading - odom_yaw_), std::cos(best_heading - odom_yaw_));
    linear_x = escape_cmd_speed_;
    angular_z = std::clamp(escape_cmd_kp_yaw_ * heading_err, -escape_cmd_max_w_, escape_cmd_max_w_);
    return true;
  }

  void DiffReplanFSM::publishPlanningDebugSignals()
  {
    const bool in_inflation = isRobotInInflation();
    const bool near_inflation = isRobotNearInflation();
    const bool fail_high = replan_fail_count_ >= std::max(1, reverse_escape_fail_threshold_);

    std_msgs::msg::Bool bmsg;
    bmsg.data = in_inflation;
    robot_in_inflation_pub_->publish(bmsg);
    bmsg.data = near_inflation;
    robot_near_inflation_pub_->publish(bmsg);
    bmsg.data = reverse_escape_active_;
    reverse_escape_active_pub_->publish(bmsg);
    bmsg.data = fail_high;
    replan_fail_high_pub_->publish(bmsg);

    std_msgs::msg::Float64MultiArray dbg;
    dbg.data = {
        static_cast<double>(in_inflation),
        static_cast<double>(near_inflation),
        static_cast<double>(reverse_escape_active_),
        static_cast<double>(fail_high),
        static_cast<double>(replan_fail_count_),
        odom_vel_.norm(),
        reverse_escape_until_ - node_->now().seconds(),
    };
    planning_debug_values_pub_->publish(dbg);
  }

  void DiffReplanFSM::handleReverseEscape()
  {
    if (!enable_reverse_escape_)
    {
      reverse_escape_active_ = false;
      return;
    }

    const bool in_inflation = isRobotInInflation();
    const bool near_inflation = isRobotNearInflation();
    const double now_sec = node_->now().seconds();
    if (!reverse_escape_active_ &&
        replan_fail_count_ >= std::max(1, reverse_escape_fail_threshold_) &&
        (in_inflation || near_inflation))
    {
      reverse_escape_active_ = true;
      reverse_escape_until_ = now_sec + std::max(0.1, reverse_escape_duration_s_);
      RCLCPP_WARN(node_->get_logger(),
                  "Activate reverse escape: in_inflation=%d near_inflation=%d replan_fail_count=%d",
                  static_cast<int>(in_inflation), static_cast<int>(near_inflation), replan_fail_count_);
    }

    if (!reverse_escape_active_)
    {
      return;
    }

    geometry_msgs::msg::Twist cmd;
    if (now_sec <= reverse_escape_until_)
    {
      if (!computeEscapeCommand(cmd.linear.x, cmd.angular.z))
      {
        cmd.linear.x = reverse_escape_linear_vel_;
        cmd.angular.z = 0.0;
      }
      recovery_cmd_pub_->publish(cmd);
      return;
    }

    reverse_escape_active_ = false;
    recovery_cmd_pub_->publish(cmd);
  }

  bool DiffReplanFSM::findNearbyFreePlanningStart(const Eigen::Vector3d &raw_start,
                                                  const Eigen::Vector3d &goal,
                                                  Eigen::Vector3d &adjusted_start) const
  {
    adjusted_start = raw_start;
    if (!planner_manager_ || !planner_manager_->grid_map_)
    {
      return false;
    }
    if (planner_manager_->grid_map_->getInflateOccupancy(raw_start) == 0)
    {
      return false;
    }

    const double res = std::max(0.05, planner_manager_->grid_map_->getResolution());
    Eigen::Vector3d dir = goal - raw_start;
    dir.z() = 0.0;
    if (dir.norm() < 1e-3)
    {
      dir = Eigen::Vector3d::UnitX();
    }
    else
    {
      dir.normalize();
    }

    double best_score = -1e18;
    bool found = false;
    for (double r = res; r <= 1.2; r += res)
    {
      for (int k = 0; k < 24; ++k)
      {
        const double ang = (2.0 * M_PI * static_cast<double>(k)) / 24.0;
        Eigen::Vector3d q = raw_start;
        q.x() += r * std::cos(ang);
        q.y() += r * std::sin(ang);
        q.z() = 0.0;
        if (planner_manager_->grid_map_->getInflateOccupancy(q) != 0)
        {
          continue;
        }

        const Eigen::Vector3d delta = q - raw_start;
        const double score = -delta.head<2>().norm() + 0.4 * delta.normalized().dot(dir);
        if (!found || score > best_score)
        {
          best_score = score;
          adjusted_start = q;
          found = true;
        }
      }
      if (found)
      {
        return true;
      }
    }
    return false;
  }

  bool DiffReplanFSM::planNextWaypointStraightInit(const Eigen::Vector3d &start_pt,
                                                   const Eigen::Vector3d &start_vel,
                                                   const Eigen::Vector3d &next_wp)
  {
    std::vector<Eigen::Vector3d> one_pt_wps;
    one_pt_wps.push_back(next_wp);
    return planner_manager_->planGlobalTrajWaypoints(
        start_pt, start_vel, Eigen::Vector3d::Zero(),
        one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  }

  bool DiffReplanFSM::planNextWaypointAstarInit(const Eigen::Vector3d &start_pt,
                                                const Eigen::Vector3d &start_vel,
                                                const Eigen::Vector3d &next_wp)
  {
    const double step_size = planner_manager_->grid_map_->getResolution();
    const int astar_ret = planner_manager_->a_star_->AstarSearch(step_size, start_pt, next_wp);
    if (astar_ret != ASTAR_RET::SUCCESS)
    {
      return false;
    }

    const std::vector<Eigen::Vector3d> astar_path = planner_manager_->a_star_->getPath();
    if (astar_path.empty())
    {
      return false;
    }

    if (enable_astar_debug_viz_)
    {
      std::vector<std::vector<Eigen::Vector3d>> a_star_vis_paths;
      a_star_vis_paths.push_back(astar_path);
      visualization_->displayAStarList(a_star_vis_paths, 500, Eigen::Vector4d(0.10, 0.90, 0.10, 1.0), 0.06);
    }

    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(astar_path.size());
    Eigen::Vector3d last_added_pt = start_pt;
    const double sample_dist = std::max(planner_manager_->grid_map_->getResolution() * 2.0,
                                        global_frontend_astar_sample_dist_);
    for (size_t i = 0; i < astar_path.size(); ++i)
    {
      const bool is_last = (i + 1 == astar_path.size());
      if (is_last || (astar_path[i] - last_added_pt).norm() >= sample_dist)
      {
        waypoints.push_back(astar_path[i]);
        last_added_pt = astar_path[i];
      }
    }

    if (waypoints.empty() || (waypoints.back() - next_wp).norm() > 1e-3)
    {
      waypoints.push_back(next_wp);
    }

    return planner_manager_->planGlobalTrajWaypoints(
        start_pt, start_vel, Eigen::Vector3d::Zero(),
        waypoints, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  }

  void DiffReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]"
         << "Drone:" << planner_manager_->pp_.drone_id << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  void DiffReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id;

    // some warnings
    if (!have_odom_ || !have_target_ || !have_trigger_ || (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_))
    {
      cout << ". Waiting for ";
    }
    if (!have_odom_)
    {
      cout << "odom,";
    }
    if (!have_target_)
    {
      cout << "target,";
    }
    if (!have_trigger_)
    {
      cout << "trigger,";
    }
    if (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_)
    {
      cout << "prev traj,";
    }

    cout << endl;
  }

  std::pair<int, DiffReplanFSM::FSM_EXEC_STATE> DiffReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void DiffReplanFSM::checkCollisionCallback()
  {
    // check ground height by the way
    if (enable_ground_height_measurement_)
    {
      double height;
      measureGroundHeight(height);
    }

    /* --------- collision check data ---------- */
    LocalTrajData *info = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    const double t_cur = node_->now().seconds() - info->start_time;
    PtsChk_t pts_chk = info->pts_chk;

    if (exec_state_ == WAIT_TARGET || exec_state_ ==  EMERGENCY_STOP || info->traj_id <= 0)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");
      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    double t_temp = t_cur; // t_temp will be changed in the next function!
    int i_start = info->traj.locatePieceIdx(t_temp);

    if (i_start >= (int)pts_chk.size())
    {
      return;
    }
    size_t j_start = 0;
    for (; i_start < (int)pts_chk.size(); ++i_start)
    {
      for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start)
      {
        if (pts_chk[i_start][j_start].first > t_cur)
        {
          goto find_ij_start;
        }
      }
    }
  find_ij_start:;

    const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
    size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
    for (size_t i = i_start; i < i_end; ++i)
    {
      for (size_t j = j_start; j < pts_chk[i].size(); ++j)
      {

        double t = pts_chk[i][j].first;
        Eigen::Vector3d p = pts_chk[i][j].second;

        bool dangerous = false;
        dangerous |= map->getInflateOccupancy(p);

        for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++)
        {
          if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
              (planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id))
          {
            continue;
          }

          double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
          if (t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration)
          {
            Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
            double dist = (p - swarm_pridicted).norm();
            double allowed_dist = planner_manager_->getSwarmClearance() + planner_manager_->traj_.swarm_traj.at(id).des_clearance;
            if (dist < allowed_dist)
            {
              RCLCPP_WARN(node_->get_logger(), "swarm distance between drone %d and drone %d is %f, too close!",
                       planner_manager_->pp_.drone_id, (int)id, dist);
              dangerous = true;
              break;
            }
          }
        }

        if (dangerous)
        {
          /* Handle the collided case immediately */
          if (planFromLocalTraj()) // Make a chance
          {
            RCLCPP_INFO(node_->get_logger(), "Plan success when detect collision. %f", t / info->duration);
            changeFSMExecState(EXEC_TRAJ, "SAFETY");
            return;
          }
          else
          {
            if (t - t_cur < emergency_time_) // 0.8s of emergency time
            {
              RCLCPP_WARN(node_->get_logger(), "Emergency stop! time=%f", t - t_cur);
              changeFSMExecState(EMERGENCY_STOP, "SAFETY");
            }
            else
            {
              RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
              changeFSMExecState(REPLAN_TRAJ, "SAFETY");
            }
            return;
          }
          break;
        }
      }
      j_start = 0;
    }
  }

  bool DiffReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    publishTrajectoryMsgs();
    return true;
  }

  bool DiffReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    if (mondify_final_goal_ && mondifyInCollisionFinalGoal()) 
    {
      RCLCPP_WARN(node_->get_logger(), "Successfully modified final_goal in callReboundReplan !!!");
    }
    planner_manager_->getLocalTarget(
        planning_horizen_, start_pt_, final_goal_,
        local_target_pt_, local_target_vel_,
        touch_goal_);

    bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_,
        local_target_pt_, local_target_vel_,
        (have_new_target_ || flag_use_poly_init),
        flag_randomPolyTraj, touch_goal_);

    have_new_target_ = false;

    if (plan_success)
    {
      publishTrajectoryMsgs();
    }

    return plan_success;
  }

  bool DiffReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) //zx-todo
  {

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    start_pt_(2) = 0.0;
    start_vel_(2) = 0.0;
    start_acc_(2) = 0.0;
    Eigen::Vector3d adjusted_start = start_pt_;
    if (findNearbyFreePlanningStart(start_pt_, final_goal_, adjusted_start))
    {
      start_pt_ = adjusted_start;
      start_vel_.setZero();
      RCLCPP_WARN(node_->get_logger(),
                  "Planning start adjusted out of inflated area for global replan: (%.2f, %.2f) -> (%.2f, %.2f)",
                  odom_pos_.x(), odom_pos_.y(), start_pt_.x(), start_pt_.y());
    }

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool DiffReplanFSM::planFromLocalTraj(const int trial_times /*=1*/)
  {
    // Always restart from current odometry to avoid drifting start point when
    // tracking lags behind planned trajectory.
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    start_pt_(2) = 0.0;
    start_vel_(2) = 0.0;
    start_acc_(2) = 0.0;
    Eigen::Vector3d adjusted_start = start_pt_;
    const Eigen::Vector3d recovery_goal = have_target_ ? final_goal_ : local_target_pt_;
    if (findNearbyFreePlanningStart(start_pt_, recovery_goal, adjusted_start))
    {
      start_pt_ = adjusted_start;
      start_vel_.setZero();
      RCLCPP_WARN(node_->get_logger(),
                  "Planning start adjusted out of inflated area for local replan: (%.2f, %.2f) -> (%.2f, %.2f)",
                  odom_pos_.x(), odom_pos_.y(), start_pt_.x(), start_pt_.y());
    }

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  bool DiffReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan)
  {
    bool success = false;
    Eigen::Vector3d planar_wp = next_wp;
    planar_wp(2) = 0.0;
    Eigen::Vector3d start_pt = odom_pos_;
    Eigen::Vector3d start_vel = odom_vel_;
    start_pt(2) = 0.0;
    start_vel(2) = 0.0;
    Eigen::Vector3d adjusted_start = start_pt;
    if (findNearbyFreePlanningStart(start_pt, planar_wp, adjusted_start))
    {
      start_pt = adjusted_start;
      start_vel.setZero();
      RCLCPP_WARN(node_->get_logger(),
                  "Global frontend start adjusted out of inflated area: (%.2f, %.2f) -> (%.2f, %.2f)",
                  odom_pos_.x(), odom_pos_.y(), start_pt.x(), start_pt.y());
    }

    const std::string mode = global_frontend_mode_;
    const bool allow_astar_fallback =
        replan_fail_count_ >= std::max(0, global_frontend_astar_fallback_fail_count_);

    if (mode == "straight_only")
    {
      success = planNextWaypointStraightInit(start_pt, start_vel, planar_wp);
    }
    else if (mode == "astar_only")
    {
      success = planNextWaypointAstarInit(start_pt, start_vel, planar_wp);
    }
    else if (mode == "astar_first")
    {
      success = planNextWaypointAstarInit(start_pt, start_vel, planar_wp);
      if (!success)
      {
        RCLCPP_WARN(node_->get_logger(), "A* frontend failed, fallback to straight-line init once.");
        success = planNextWaypointStraightInit(start_pt, start_vel, planar_wp);
      }
    }
    else
    {
      success = planNextWaypointStraightInit(start_pt, start_vel, planar_wp);
      if (!success || allow_astar_fallback)
      {
        if (!success)
        {
          RCLCPP_WARN(node_->get_logger(), "Straight-line global init failed, fallback to A* frontend.");
        }
        else
        {
          RCLCPP_WARN(node_->get_logger(),
                      "Replan failure count=%d reached threshold=%d, switch this global init to A* frontend.",
                      replan_fail_count_, global_frontend_astar_fallback_fail_count_);
        }
        success = planNextWaypointAstarInit(start_pt, start_vel, planar_wp);
      }
    }

    RCLCPP_INFO(node_->get_logger(), "[DEBUG] Return from planGlobalTrajWaypoints: %d", success);

    // visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);
    if (success)
    {
      final_goal_ = planar_wp;
      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
      if (i_end <= 0)
      {
        RCLCPP_WARN(node_->get_logger(), "Global trajectory duration is too short for visualization samples.");
        i_end = 1;
      }
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
      }
      have_target_ = true;
      have_new_target_ = true;
      /*** FSM ***/
      if (exec_state_ != WAIT_TARGET && flag_2replan && exec_state_ != EMERGENCY_STOP)
      {
        // Preserve wait semantics without nested spin_some(node_):
        // schedule a short wait until FSM naturally reaches EXEC_TRAJ, then switch to REPLAN_TRAJ.
        pending_replan_transition_ = true;
        pending_replan_deadline_ = node_->now().seconds() + 0.5;
      }
      else if(exec_state_ == EMERGENCY_STOP)
      {
        return true;
      }
      // visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
       visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    }
    return success;
  }

  bool DiffReplanFSM::mondifyInCollisionFinalGoal()
  {
    if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_))
    {
      Eigen::Vector3d orig_goal = final_goal_;
      double t_step = planner_manager_->grid_map_->getResolution() / planner_manager_->pp_.max_vel_;
      for (double t = planner_manager_->traj_.global_traj.duration; t > 0; t -= t_step)
      {
        Eigen::Vector3d pt = planner_manager_->traj_.global_traj.traj.getPos(t);
        if (!planner_manager_->grid_map_->getInflateOccupancy(pt))
        {
          for (int i = 6; i > 0; i--)
          {
            if (t - i * t_step > 0)
            {
              Eigen::Vector3d pt_tmp = planner_manager_->traj_.global_traj.traj.getPos(t - i * t_step);
              if (!planner_manager_->grid_map_->getInflateOccupancy(pt_tmp))
              {
                pt = pt_tmp;
                break;
              }
            }
          }
          if (planNextWaypoint(pt, false)) // final_goal_=pt inside if success
          {
            RCLCPP_INFO(node_->get_logger(), "Current in-collision waypoint (%.3f, %.3f %.3f) has been modified to (%.3f, %.3f %.3f)",
                     orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2));
            return true;
          }
        }

        if (t <= t_step)
        {
          RCLCPP_ERROR(node_->get_logger(), "Can't find any collision-free point on global traj.");
        }
      }
    }

    return false;
  }

  void DiffReplanFSM::waypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, 0.0);
    if (planner_manager_->grid_map_->getInflateOccupancy(end_wp) == -1)
    {
      RCLCPP_WARN(node_->get_logger(), "The goal is outside the safe fence, ignore this goal!");
      return;
    }
    RCLCPP_INFO(node_->get_logger(), "Received goal: %f, %f, %f", end_wp(0), end_wp(1), end_wp(2));
    if (planNextWaypoint(end_wp, true))
    {
      last_target_change_time_ = node_->now().seconds();
      have_trigger_ = true;
    }
  }

  void DiffReplanFSM::readGivenWpsAndPlan()
  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = 0.0;
    }

    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      rclcpp::sleep_for(std::chrono::milliseconds(1));
    }

    // plan first global waypoint
    wpt_id_ = 0;
    planNextWaypoint(wps_[wpt_id_], true);
  }

  void DiffReplanFSM::mandatoryStopCallback(const std_msgs::msg::Empty::SharedPtr msg)
  {
    (void)msg;
    mandatory_stop_ = true;
    RCLCPP_ERROR(node_->get_logger(), "Received a mandatory stop command!");
    changeFSMExecState(EMERGENCY_STOP, "Mandatory Stop");
    enable_fail_safe_ = false;
  }

  void DiffReplanFSM::externalReplanCallback(const std_msgs::msg::Empty::SharedPtr msg)
  {
    (void)msg;
    if (!enable_external_replan_trigger_)
    {
      return;
    }

    const double t_now = node_->now().seconds();
    if (t_now - last_external_replan_time_ < std::max(0.0, external_replan_min_interval_))
    {
      return;
    }
    last_external_replan_time_ = t_now;

    if (!have_odom_ || !have_target_ || mandatory_stop_)
    {
      return;
    }

    if (exec_state_ == EMERGENCY_STOP)
    {
      return;
    }

    if (exec_state_ == EXEC_TRAJ)
    {
      changeFSMExecState(REPLAN_TRAJ, "EXT_REPLAN_TOPIC");
    }
    else if (exec_state_ == WAIT_TARGET || exec_state_ == INIT)
    {
      have_trigger_ = true;
      changeFSMExecState(GEN_NEW_TRAJ, "EXT_REPLAN_TOPIC");
    }
  }

  void DiffReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = 0.0;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = 0.0;
    const auto &q = msg->pose.pose.orientation;
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    odom_yaw_ = std::atan2(siny_cosp, cosy_cosp);

    have_odom_ = true;
  }

  void DiffReplanFSM::triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    (void)msg;
    have_trigger_ = true;
    cout << "Triggered!" << endl;
  }

  void DiffReplanFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::msg::MINCOTraj::ConstSharedPtr &msg)
  {
    const size_t recv_id = (size_t)msg->drone_id;
    if ((int)recv_id == planner_manager_->pp_.drone_id) // myself
      return;

    if (msg->drone_id < 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "drone_id < 0 is not allowed in a swarm system!");
      return;
    }
    if (msg->order != 5)
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support trajectory order equals 5 now!");
      return;
    }
    if (msg->duration.size() != (msg->inner_x.size() + 1))
    {
      RCLCPP_ERROR(node_->get_logger(), "WRONG trajectory parameters.");
      return;
    }
    const rclcpp::Time msg_start_time(msg->start_time);

    if (planner_manager_->traj_.swarm_traj.size() > recv_id &&
        planner_manager_->traj_.swarm_traj[recv_id].drone_id == (int)recv_id &&
      msg_start_time.seconds() - planner_manager_->traj_.swarm_traj[recv_id].start_time <= 0)
    {
      RCLCPP_WARN(node_->get_logger(), "Received drone %d's trajectory out of order or duplicated, abandon it.", (int)recv_id);
      return;
    }

    rclcpp::Time t_now = node_->now();
    if (abs((t_now - msg_start_time).seconds()) > 0.25)
    {

      if (abs((t_now - msg_start_time).seconds()) < 10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
      {
        RCLCPP_WARN(node_->get_logger(), "Time stamp diff: Local - Remote Agent %d = %fs",
                 msg->drone_id, (t_now - msg_start_time).seconds());
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!",
                  msg->drone_id, (t_now - msg_start_time).seconds());
        return;
      }
    }

    /* Fill up the buffer */
    if (planner_manager_->traj_.swarm_traj.size() <= recv_id)
    {
      for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++)
      {
        LocalTrajData blank;
        blank.drone_id = -1;
        blank.start_time = 0.0;
        planner_manager_->traj_.swarm_traj.push_back(blank);
      }
    }

    if (msg_start_time.seconds() <= planner_manager_->traj_.swarm_traj[recv_id].start_time) // This must be called after buffer fill-up
    {
      RCLCPP_WARN(node_->get_logger(), "Old traj received, ignored.");
      return;
    }

    /* Parse and store data */

    int piece_nums = msg->duration.size();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << msg->start_p[0], msg->start_v[0], msg->start_a[0],
        msg->start_p[1], msg->start_v[1], msg->start_a[1],
        msg->start_p[2], msg->start_v[2], msg->start_a[2];
    tailState << msg->end_p[0], msg->end_v[0], msg->end_a[0],
        msg->end_p[1], msg->end_v[1], msg->end_a[1],
        msg->end_p[2], msg->end_v[2], msg->end_a[2];
    Eigen::MatrixXd innerPts(3, piece_nums - 1);
    Eigen::VectorXd durations(piece_nums);
    for (int i = 0; i < piece_nums - 1; i++)
      innerPts.col(i) << msg->inner_x[i], msg->inner_y[i], msg->inner_z[i];
    for (int i = 0; i < piece_nums; i++)
      durations(i) = msg->duration[i];
    poly_traj::MinJerkOpt MJO;
    MJO.reset(headState, tailState, piece_nums);
    MJO.generate(innerPts, durations);

    /* Ignore the trajectories that are far away */
    Eigen::MatrixXd cps_chk = MJO.getInitConstraintPoints(5); // K = 5, such accuracy is sufficient
    bool far_away = true;
    for (int i = 0; i < cps_chk.cols(); ++i)
    {
      if ((cps_chk.col(i) - odom_pos_).norm() < planner_manager_->pp_.planning_horizen_ * 4 / 3) // close to me that can not be ignored
      {
        far_away = false;
        break;
      }
    }
    if (!far_away || !have_recv_pre_agent_) // Accept a far traj if no previous agent received
    {
      poly_traj::Trajectory trajectory = MJO.getTraj();
      planner_manager_->traj_.swarm_traj[recv_id].traj = trajectory;
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = recv_id;
      planner_manager_->traj_.swarm_traj[recv_id].traj_id = msg->traj_id;
      planner_manager_->traj_.swarm_traj[recv_id].start_time = msg_start_time.seconds();
      planner_manager_->traj_.swarm_traj[recv_id].duration = trajectory.getTotalDuration();
      planner_manager_->traj_.swarm_traj[recv_id].start_pos = trajectory.getPos(0.0);
      planner_manager_->traj_.swarm_traj[recv_id].des_clearance = msg->des_clearance;

      /* Check Collision */
      if (planner_manager_->checkCollision(recv_id))
      {
        changeFSMExecState(REPLAN_TRAJ, "SWARM_CHECK");
      }

      /* Check if receive agents have lower drone id */
      if (!have_recv_pre_agent_)
      {
        if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id)
        {
          for (int i = 0; i < planner_manager_->pp_.drone_id; ++i)
          {
            if (planner_manager_->traj_.swarm_traj[i].drone_id != i)
            {
              break;
            }

            have_recv_pre_agent_ = true;
          }
        }
      }
    }
    else
    {
      planner_manager_->traj_.swarm_traj[recv_id].drone_id = -1; // Means this trajectory is invalid
    }
  }

  void DiffReplanFSM::polyTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, traj_utils::msg::MINCOTraj &MINCO_msg)
  {

    auto data = &planner_manager_->traj_.local_traj;
    Eigen::VectorXd durs = data->traj.getDurations();
    int piece_num = data->traj.getPieceNum();

    poly_msg.drone_id = planner_manager_->pp_.drone_id;
    poly_msg.traj_id = data->traj_id;
    {
      int64_t ns = static_cast<int64_t>(data->start_time * 1e9);
      poly_msg.start_time.sec = static_cast<int32_t>(ns / 1000000000LL);
      poly_msg.start_time.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    }
    poly_msg.order = 5; // todo, only support order = 5 now.
    poly_msg.duration.resize(piece_num);
    poly_msg.coef_x.resize(6 * piece_num);
    poly_msg.coef_y.resize(6 * piece_num);
    poly_msg.coef_z.resize(6 * piece_num);
    for (int i = 0; i < piece_num; ++i)
    {
      poly_msg.duration[i] = durs(i);

      poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
      int i6 = i * 6;
      for (int j = 0; j < 6; j++)
      {
        poly_msg.coef_x[i6 + j] = cMat(0, j);
        poly_msg.coef_y[i6 + j] = cMat(1, j);
        poly_msg.coef_z[i6 + j] = cMat(2, j);
      }
    }

    MINCO_msg.drone_id = planner_manager_->pp_.drone_id;
    MINCO_msg.traj_id = data->traj_id;
    {
      int64_t ns = static_cast<int64_t>(data->start_time * 1e9);
      MINCO_msg.start_time.sec = static_cast<int32_t>(ns / 1000000000LL);
      MINCO_msg.start_time.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    }
    MINCO_msg.order = 5; // todo, only support order = 5 now.
    MINCO_msg.duration.resize(piece_num);
    MINCO_msg.des_clearance = planner_manager_->getSwarmClearance();
    Eigen::Vector3d vec;
    vec = data->traj.getPos(0);
    MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
    vec = data->traj.getVel(0);
    MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
    vec = data->traj.getAcc(0);
    MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
    vec = data->traj.getPos(data->duration);
    MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
    vec = data->traj.getVel(data->duration);
    MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
    vec = data->traj.getAcc(data->duration);
    MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
    MINCO_msg.inner_x.resize(piece_num - 1);
    MINCO_msg.inner_y.resize(piece_num - 1);
    MINCO_msg.inner_z.resize(piece_num - 1);
    Eigen::MatrixXd pos = data->traj.getPositions();
    for (int i = 0; i < piece_num - 1; i++)
    {
      MINCO_msg.inner_x[i] = pos(0, i + 1);
      MINCO_msg.inner_y[i] = pos(1, i + 1);
      MINCO_msg.inner_z[i] = pos(2, i + 1);
    }
    for (int i = 0; i < piece_num; i++)
      MINCO_msg.duration[i] = durs[i];
  }

  trajectory_generation_msgs::msg::TrajectoryPoly DiffReplanFSM::polyTraj2TrackingROSMsg() const
  {
    trajectory_generation_msgs::msg::TrajectoryPoly tracking_msg;

    const auto *data = &planner_manager_->traj_.local_traj;
    const Eigen::VectorXd durs = data->traj.getDurations();
    const int piece_num = data->traj.getPieceNum();

    {
      const int64_t ns = static_cast<int64_t>(data->start_time * 1e9);
      tracking_msg.start_time.sec = static_cast<int32_t>(ns / 1000000000LL);
      tracking_msg.start_time.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    }

    tracking_msg.motion_mode = 0;
    tracking_msg.duration.resize(piece_num);
    tracking_msg.coef_x.resize(4 * piece_num);
    tracking_msg.coef_y.resize(4 * piece_num);

    for (int i = 0; i < piece_num; ++i)
    {
      const auto piece = data->traj.getPiece(i);
      const double T = std::max(1e-3, durs(i));
      const Eigen::Vector3d p0 = piece.getPos(0.0);
      const Eigen::Vector3d v0 = piece.getVel(0.0);
      const Eigen::Vector3d p1 = piece.getPos(T);
      const Eigen::Vector3d v1 = piece.getVel(T);

      const Eigen::Vector3d a = ((v1 + v0) * T - 2.0 * (p1 - p0)) / (T * T * T);
      const Eigen::Vector3d b = (3.0 * (p1 - p0) - (v1 + 2.0 * v0) * T) / (T * T);
      const Eigen::Vector3d c = v0;
      const Eigen::Vector3d d = p0;

      const int i4 = i * 4;
      tracking_msg.duration[i] = static_cast<float>(T);
      tracking_msg.coef_x[i4 + 0] = static_cast<float>(a.x());
      tracking_msg.coef_x[i4 + 1] = static_cast<float>(b.x());
      tracking_msg.coef_x[i4 + 2] = static_cast<float>(c.x());
      tracking_msg.coef_x[i4 + 3] = static_cast<float>(d.x());
      tracking_msg.coef_y[i4 + 0] = static_cast<float>(a.y());
      tracking_msg.coef_y[i4 + 1] = static_cast<float>(b.y());
      tracking_msg.coef_y[i4 + 2] = static_cast<float>(c.y());
      tracking_msg.coef_y[i4 + 3] = static_cast<float>(d.y());
    }

    return tracking_msg;
  }

  void DiffReplanFSM::publishTrajectoryMsgs()
  {
    traj_utils::msg::PolyTraj poly_msg;
    traj_utils::msg::MINCOTraj MINCO_msg;
    polyTraj2ROSMsg(poly_msg, MINCO_msg);
    poly_traj_pub_->publish(poly_msg);
    broadcast_ploytraj_pub_->publish(MINCO_msg);

    if (tracking_poly_traj_pub_)
    {
      tracking_poly_traj_pub_->publish(polyTraj2TrackingROSMsg());
    }
  }

  bool DiffReplanFSM::measureGroundHeight(double &height)
  {
    if (planner_manager_->traj_.local_traj.pts_chk.size() < 3) // means planning have not started
    {
      return false;
    }

    auto traj = &planner_manager_->traj_.local_traj;
    auto map = planner_manager_->grid_map_;
    rclcpp::Time t_now = node_->now();

    double forward_t = 2.0 / planner_manager_->pp_.max_vel_; //2.0m
    double traj_t = (t_now.seconds() - traj->start_time) + forward_t;
    if (traj_t <= traj->duration)
    {
      Eigen::Vector3d forward_p = traj->traj.getPos(traj_t);

      double reso = map->getResolution();
      for (;; forward_p(2) -= reso)
      {
        int ret = map->getOccupancy(forward_p);
        if (ret == -1) // reach map bottom
        {
          return false;
        }
        if (ret == 1) // reach the ground
        {
          height = forward_p(2);

          std_msgs::msg::Float64 height_msg;
          height_msg.data = height;
          ground_height_pub_->publish(height_msg);

          return true;
        }
      }
    }

    return false;
  }
  Eigen::Vector3d DiffReplanFSM::projectPointToLineSegment(const Eigen::Vector3d& a,
                                                          const Eigen::Vector3d& b,
                                                          const Eigen::Vector3d& p)
  {
      double t = 0.0;
      Eigen::Vector3d ab = b - a;
      double ab2 = ab.squaredNorm();   
      double ab_norm = ab.norm();
      if (ab2 < 1e-8)                  
      {
        t = 0.0;
        return a;
      }
      t = (p - a).dot(ab) / ab2;       
      if (t < 0.0)                     
      {
        t = 0.0;
        return a;
      }
      else if (t > 1.0)                
      {
        t = 1.0;
        return b;
      }
      return a + t * ab;
  }
} // namespace diff_planner
