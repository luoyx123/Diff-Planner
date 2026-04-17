// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <thread>
#include <algorithm>
#include <cmath>

namespace diff_planner
{
  double DiffPlannerManager::queryTerrainHeight(double x, double y) const
  {
    double z = grid_map_->getElevation(x, y);
    if (z == UNKNOWN_HEIGHT)
    {
      z = grid_map_->getNearestKnownElevation(x, y, std::max(terrain_speedup_lookahead_, 0.4));
    }
    return z;
  }

  double DiffPlannerManager::computeUphillSpeedScale(const Eigen::Vector3d &from,
                                                     const Eigen::Vector3d &to) const
  {
    if (!enable_terrain_speedup_)
    {
      return 1.0;
    }

    const Eigen::Vector2d delta_xy = (to - from).head<2>();
    const double dist_xy = delta_xy.norm();
    if (dist_xy < 1e-3)
    {
      return 1.0;
    }

    const double z0 = queryTerrainHeight(from.x(), from.y());
    const double z1 = queryTerrainHeight(to.x(), to.y());
    if (z0 == UNKNOWN_HEIGHT || z1 == UNKNOWN_HEIGHT)
    {
      return 1.0;
    }

    const double uphill_grade = std::max(0.0, (z1 - z0) / dist_xy);
    if (uphill_grade <= 1e-3)
    {
      return 1.0;
    }

    const double grade_used = std::min(uphill_grade, std::max(1e-3, terrain_speedup_grade_cap_));
    const double scale = 1.0 + terrain_speedup_gain_ * grade_used;
    return std::clamp(scale, 1.0, std::max(1.0, terrain_speedup_max_scale_));
  }

  double DiffPlannerManager::computeLaunchBoostScale(const Eigen::Vector3d &from,
                                                     const Eigen::Vector3d &to,
                                                     const Eigen::Vector3d &start_vel) const
  {
    if (!enable_terrain_launch_boost_)
    {
      return 1.0;
    }

    Eigen::Vector3d planar_start_vel = start_vel;
    planar_start_vel(2) = 0.0;
    if (planar_start_vel.norm() > terrain_launch_boost_low_speed_thresh_)
    {
      return 1.0;
    }

    const Eigen::Vector2d delta_xy = (to - from).head<2>();
    const double dist_xy = delta_xy.norm();
    if (dist_xy < 1e-3)
    {
      return 1.0;
    }

    const double z0 = queryTerrainHeight(from.x(), from.y());
    const double z1 = queryTerrainHeight(to.x(), to.y());
    if (z0 == UNKNOWN_HEIGHT || z1 == UNKNOWN_HEIGHT)
    {
      return 1.0;
    }

    const double uphill_grade = std::max(0.0, (z1 - z0) / dist_xy);
    if (uphill_grade < terrain_launch_boost_min_uphill_grade_)
    {
      return 1.0;
    }

    const double capped_grade = std::min(uphill_grade, std::max(1e-3, terrain_speedup_grade_cap_));
    const double grade_ratio = capped_grade / std::max(1e-3, terrain_launch_boost_min_uphill_grade_);
    return std::clamp(1.0 + terrain_speedup_gain_ * grade_ratio, 1.0,
                      std::max(1.0, terrain_launch_boost_max_scale_));
  }

  // SECTION interfaces for setup and query

  DiffPlannerManager::DiffPlannerManager() {}

  DiffPlannerManager::~DiffPlannerManager() { std::cout << "des manager" << std::endl; }

  void DiffPlannerManager::initPlanModules(const rclcpp::Node::SharedPtr &nh, PlanningVisualization::Ptr vis)
  {
    node_ = nh;
    /* read algorithm parameters */

    pp_.max_vel_ = nh->declare_parameter("manager/max_vel", -1.0);
    pp_.max_acc_ = nh->declare_parameter("manager/max_acc", -1.0);
    pp_.feasibility_tolerance_ = nh->declare_parameter("manager/feasibility_tolerance", 0.0);
    pp_.polyTraj_piece_length = nh->declare_parameter("manager/polyTraj_piece_length", -1.0);
    pp_.planning_horizen_ = nh->declare_parameter("manager/planning_horizon", 5.0);
    pp_.use_multitopology_trajs = nh->declare_parameter("manager/use_multitopology_trajs", false);
    pp_.drone_id = nh->declare_parameter("manager/drone_id", -1);
    max_init_piece_num_ = std::clamp(static_cast<int>(nh->declare_parameter("manager/max_init_piece_num", 64L)), 2, 256);
    max_global_waypoint_num_ = std::clamp(static_cast<int>(nh->declare_parameter("manager/max_global_waypoint_num", 64L)), 2, 256);
    enable_turn_time_allocation_ = nh->declare_parameter("manager/enable_turn_time_allocation", true);
    turn_time_k_dist_ = nh->declare_parameter("manager/turn_time_k_dist", 1.0);
    turn_time_k_yaw_ = nh->declare_parameter("manager/turn_time_k_yaw", 0.5);
    turn_time_vmax_ = nh->declare_parameter("manager/turn_time_vmax", pp_.max_vel_);
    turn_time_amax_ = nh->declare_parameter("manager/turn_time_amax", pp_.max_acc_);
    turn_time_min_piece_dt_ = nh->declare_parameter("manager/turn_time_min_piece_dt", 0.08);
    enable_relaxed_init_minco_ = nh->declare_parameter("manager/enable_relaxed_init_minco", true);
    relaxed_init_time_scale_ = nh->declare_parameter("manager/relaxed_init_time_scale", 1.15);
    enable_frontend_time_debug_ = nh->declare_parameter("manager/enable_frontend_time_debug", false);
    enable_terrain_speedup_ = nh->declare_parameter("manager/enable_terrain_speedup", true);
    terrain_speedup_lookahead_ = nh->declare_parameter("manager/terrain_speedup_lookahead", 0.6);
    terrain_speedup_grade_cap_ = nh->declare_parameter("manager/terrain_speedup_grade_cap", 0.35);
    terrain_speedup_gain_ = nh->declare_parameter("manager/terrain_speedup_gain", 1.2);
    terrain_speedup_max_scale_ = nh->declare_parameter("manager/terrain_speedup_max_scale", 1.8);
    max_step_up_height_ = nh->declare_parameter("manager/max_step_up_height", 0.15);
    max_step_down_height_ = nh->declare_parameter("manager/max_step_down_height", 0.03);
    enable_terrain_launch_boost_ = nh->declare_parameter("manager/enable_terrain_launch_boost", true);
    terrain_launch_boost_min_uphill_grade_ = nh->declare_parameter("manager/terrain_launch_boost_min_uphill_grade", 0.10);
    terrain_launch_boost_max_scale_ = nh->declare_parameter("manager/terrain_launch_boost_max_scale", 2.2);
    terrain_launch_boost_low_speed_thresh_ = nh->declare_parameter("manager/terrain_launch_boost_low_speed_thresh", 0.25);
    init_innerPs_buf_.resize(3, max_init_piece_num_ - 1);
    init_piece_dur_buf_.resize(max_init_piece_num_);
    global_innerPts_buf_.resize(3, max_global_waypoint_num_ - 1);
    global_time_vec_buf_.resize(max_global_waypoint_num_);

    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    ploy_traj_opt_.reset(new PolyTrajOptimizer);
    ploy_traj_opt_->setParam(nh);
    ploy_traj_opt_->setEnvironment(grid_map_);

    visualization_ = vis;

    ploy_traj_opt_->setSwarmTrajs(&traj_.swarm_traj);
    ploy_traj_opt_->setDroneId(pp_.drone_id);

    a_star_.reset(new AStar);
    a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
    a_star_->setTerrainStepLimits(max_step_up_height_, max_step_down_height_);
  }

  bool DiffPlannerManager::reboundReplan(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
      const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
      const bool flag_randomPolyTraj, const bool touch_goal)
  {
    rclcpp::Time t_start = node_->now();
    rclcpp::Duration t_init(0, 0), t_opt(0, 0);

    static int count = 0;
    cout << "\033[47;30m\n[" << t_start.seconds() << "] Drone " << pp_.drone_id << " Replan " << count++ << "\033[0m" << endl;
    // cout.precision(3);
    // cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
    //      << endl;
    // if ((start_pt - local_target_pt).norm() < 0.2)
    //   cout << "Close to goal" << endl;

    /*** STEP 1: INIT ***/
    ploy_traj_opt_->setIfTouchGoal(touch_goal);
    double ts = pp_.polyTraj_piece_length / std::max(pp_.max_vel_, 1e-3);
    if (!std::isfinite(ts) || ts < 0.08)
    {
      // Too small segment time often causes huge gradients and line-search collapse.
      ts = 0.08;
    }

    poly_traj::MinJerkOpt initMJO;
    if (!computeInitState(start_pt, start_vel, start_acc, local_target_pt, local_target_vel,
                          flag_polyInit, flag_randomPolyTraj, ts, initMJO))
    {
      return false;
    }

    Eigen::MatrixXd cstr_pts = initMJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
    vector<std::pair<int, int>> segments;
    if (ploy_traj_opt_->finelyCheckAndSetConstraintPoints(segments, initMJO, true) == PolyTrajOptimizer::CHK_RET::ERR)
    {
      return false;
    }
    const auto &a_star_paths = ploy_traj_opt_->getLatestAStarPaths();
    if (!a_star_paths.empty())
    {
      visualization_->displayAStarList(a_star_paths, pp_.drone_id * 100);
    }

    t_init = node_->now() - t_start;

    std::vector<Eigen::Vector3d> point_set;
    for (int i = 0; i < cstr_pts.cols(); ++i)
      point_set.push_back(cstr_pts.col(i));
    visualization_->displayInitPathList(point_set, 0.2, 0);

    t_start = node_->now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;
    poly_traj::MinJerkOpt best_MJO;

    // ROS_ERROR("BBBB");

    if (pp_.use_multitopology_trajs)
    {
      std::vector<ConstraintPoints> trajs = ploy_traj_opt_->distinctiveTrajs(segments);
      Eigen::VectorXi success = Eigen::VectorXi::Zero(trajs.size());
      poly_traj::Trajectory initTraj = initMJO.getTraj();
      int PN = initTraj.getPieceNum();
      Eigen::MatrixXd all_pos = initTraj.getPositions();
      Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
      Eigen::Matrix<double, 3, 3> headState, tailState;
      headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
      tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
      double final_cost, min_cost = 999999.0;

      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        ploy_traj_opt_->setConstraintPoints(trajs[i]);
        ploy_traj_opt_->setUseMultitopologyTrajs(true);
        if (ploy_traj_opt_->optimizeTrajectory(headState, tailState,
                                               innerPts, initTraj.getDurations(), final_cost))
        {
          success[i] = true;

          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            best_MJO = ploy_traj_opt_->getMinJerkOpt();
            flag_success = true;
          }

          // visualization
          Eigen::MatrixXd ctrl_pts_temp = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
          std::vector<Eigen::Vector3d> point_set;
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
      }

      t_opt = node_->now() - t_start;

      if (trajs.size() > 1)
      {
        cout << "\033[1;33m"
             << "multi-trajs=" << trajs.size() << ",\033[1;0m"
             << " Success:fail=" << success.sum() << ":" << success.size() - success.sum() << endl;
      }

      visualization_->displayMultiOptimalPathList(vis_trajs, 0.1); // This visuallization will take up several milliseconds.
    }
    else
    {
      poly_traj::Trajectory initTraj = initMJO.getTraj();
      int PN = initTraj.getPieceNum();
      Eigen::MatrixXd all_pos = initTraj.getPositions();
      Eigen::MatrixXd innerPts = all_pos.block(0, 1, 3, PN - 1);
      Eigen::Matrix<double, 3, 3> headState, tailState;
      headState << initTraj.getJuncPos(0), initTraj.getJuncVel(0), initTraj.getJuncAcc(0);
      tailState << initTraj.getJuncPos(PN), initTraj.getJuncVel(PN), initTraj.getJuncAcc(PN);
      double final_cost;
      flag_success = ploy_traj_opt_->optimizeTrajectory(headState, tailState,
                                                        innerPts, initTraj.getDurations(), final_cost);
      best_MJO = ploy_traj_opt_->getMinJerkOpt();

      t_opt = node_->now() - t_start;
    }

    /*** STEP 3: Store and display results ***/
    cout << "Success=" << (flag_success ? "yes" : "no") << endl;
    if (flag_success)
    {
      static double sum_time = 0;
      static int count_success = 0;
      sum_time += (t_init + t_opt).seconds();
      count_success++;
      printf("Time:\033[42m%.3fms,\033[0m init:%.3fms, optimize:%.3fms, avg=%.3fms\n",
             (t_init + t_opt).seconds() * 1000, t_init.seconds() * 1000, t_opt.seconds() * 1000, sum_time / count_success * 1000);
      // cout << "total time:\033[42m" << (t_init + t_opt).toSec()
      //      << "\033[0m,init:" << t_init.toSec()
      //      << ",optimize:" << t_opt.toSec()
      //      << ",avg_time=" << sum_time / count_success << endl;

      setLocalTrajFromOpt(best_MJO, touch_goal);
      cstr_pts = best_MJO.getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
      visualization_->displayOptimalList(cstr_pts, 0);

      continous_failures_count_ = 0;
    }
    else
    {
      cstr_pts = ploy_traj_opt_->getMinJerkOpt().getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_());
      visualization_->displayFailedList(cstr_pts, 0);

      continous_failures_count_++;
    }

    return flag_success;
  }

  bool DiffPlannerManager::computeInitState(
      const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
      const Eigen::Vector3d &local_target_pt, const Eigen::Vector3d &local_target_vel,
      const bool flag_polyInit, const bool flag_randomPolyTraj, const double &ts,
      poly_traj::MinJerkOpt &initMJO)
  {
    Eigen::Vector3d start_pt_planar = start_pt;
    Eigen::Vector3d start_vel_planar = start_vel;
    Eigen::Vector3d start_acc_planar = start_acc;
    Eigen::Vector3d local_target_pt_planar = local_target_pt;
    Eigen::Vector3d local_target_vel_planar = local_target_vel;
    start_pt_planar(2) = 0.0;
    start_vel_planar(2) = 0.0;
    start_acc_planar(2) = 0.0;
    local_target_pt_planar(2) = 0.0;
    local_target_vel_planar(2) = 0.0;

    static bool flag_first_call = true;

    if (flag_first_call || flag_polyInit) /*** case 1: polynomial initialization ***/
    {
      flag_first_call = false;

      /* basic params */
      // Eigen::MatrixXd innerPs;
      // Eigen::VectorXd piece_dur_vec;
      // int piece_nums;
      Eigen::Matrix3d headState, tailState;
      headState << start_pt_planar, start_vel_planar, start_acc_planar;
      tailState << local_target_pt_planar, local_target_vel_planar, Eigen::Vector3d::Zero();

      auto applyTurnAwareTimeAndGenerate = [&](auto innerPsView, int piece_nums)
      {
        auto piece_dur_vec = init_piece_dur_buf_.head(piece_nums);

        if (enable_turn_time_allocation_)
        {
          std::vector<Eigen::Vector3d> knots;
          knots.reserve(piece_nums + 1);
          knots.push_back(start_pt_planar);
          for (int i = 0; i < innerPsView.cols(); ++i)
          {
            knots.push_back(innerPsView.col(i));
          }
          knots.push_back(local_target_pt_planar);

          std::vector<double> seg_w(piece_nums, 0.0);
          std::vector<double> turn_angles(piece_nums + 1, 0.0);

          double s1 = 0.0;
          for (int i = 0; i < piece_nums; ++i)
          {
            const Eigen::Vector3d d = knots[i + 1] - knots[i];
            const double len = d.norm();
            s1 += len;
            const double terrain_speed_scale = computeUphillSpeedScale(knots[i], knots[i + 1]);
            const double launch_boost_scale =
                (i == 0) ? computeLaunchBoostScale(knots[i], knots[i + 1], start_vel_planar) : 1.0;
            seg_w[i] = std::max(1e-6, turn_time_k_dist_ * len /
                                           std::max(1e-3, terrain_speed_scale * launch_boost_scale));
          }

          double s2 = 0.0;
          for (int i = 1; i < piece_nums; ++i)
          {
            Eigen::Vector3d v1 = knots[i] - knots[i - 1];
            Eigen::Vector3d v2 = knots[i + 1] - knots[i];
            v1(2) = 0.0;
            v2(2) = 0.0;
            const double n1 = v1.norm();
            const double n2 = v2.norm();
            if (n1 > 1e-6 && n2 > 1e-6)
            {
              const double c = std::clamp(v1.dot(v2) / (n1 * n2), -1.0, 1.0);
              const double ang = std::acos(c);
              turn_angles[i] = ang;
              s2 += ang;
            }
          }

          for (int i = 0; i < piece_nums; ++i)
          {
            const double ang_l = (i > 0) ? turn_angles[i] : 0.0;
            const double ang_r = (i < piece_nums - 1) ? turn_angles[i + 1] : 0.0;
            seg_w[i] += 0.5 * turn_time_k_yaw_ * (ang_l + ang_r);
          }

          const double s = std::max(1e-6, turn_time_k_dist_ * s1 + turn_time_k_yaw_ * s2);
          const double v_ref = std::max(1e-3, turn_time_vmax_);
          const double a_ref = std::max(1e-3, turn_time_amax_);
          const double t_acc = v_ref / a_ref;
          const double s_acc = 0.5 * a_ref * t_acc * t_acc;
          double total_t = 0.0;
          if (s < 2.0 * s_acc)
          {
            total_t = 2.0 * std::sqrt(s / a_ref);
          }
          else
          {
            total_t = 2.0 * t_acc + (s - 2.0 * s_acc) / v_ref;
          }

          total_t = std::max(total_t, piece_nums * std::max(0.02, turn_time_min_piece_dt_));

          double sum_w = 0.0;
          for (double w : seg_w)
          {
            sum_w += std::max(1e-6, w);
          }
          if (sum_w < 1e-6)
          {
            piece_dur_vec.setConstant(total_t / piece_nums);
          }
          else
          {
            const double min_dt = std::max(0.02, turn_time_min_piece_dt_);
            double sum_dt = 0.0;
            for (int i = 0; i < piece_nums; ++i)
            {
              const double dt = std::max(min_dt, total_t * seg_w[i] / sum_w);
              piece_dur_vec(i) = dt;
              sum_dt += dt;
            }
            if (sum_dt > 1e-6)
            {
              piece_dur_vec *= (total_t / sum_dt);
            }
          }

          if (enable_frontend_time_debug_)
          {
            const double dt_min = piece_dur_vec.minCoeff();
            const double dt_max = piece_dur_vec.maxCoeff();
            const double dt_mean = piece_dur_vec.sum() / std::max(1, piece_nums);
            RCLCPP_INFO(node_->get_logger(),
                        "[FRONTEND_TA] pieces=%d s1=%.3f s2=%.3f total_t=%.3f dt[min/mean/max]=[%.3f/%.3f/%.3f] k=[%.2f,%.2f] vmax=%.2f amax=%.2f",
                        piece_nums, s1, s2, total_t, dt_min, dt_mean, dt_max,
                        turn_time_k_dist_, turn_time_k_yaw_, v_ref, a_ref);
          }
        }
        else
        {
          piece_dur_vec.setConstant(ts);

          if (enable_frontend_time_debug_)
          {
            RCLCPP_INFO(node_->get_logger(),
                        "[FRONTEND_TA] disabled, uniform dt=%.3f, pieces=%d",
                        ts, piece_nums);
          }
        }

        if (enable_relaxed_init_minco_)
        {
          poly_traj::MinJerkOpt relaxed_mjo;
          relaxed_mjo.reset(headState, tailState, piece_nums);
          auto relax_dur = global_time_vec_buf_.head(piece_nums);
          relax_dur = piece_dur_vec * std::max(1.0, relaxed_init_time_scale_);
          relaxed_mjo.generate(innerPsView, relax_dur);

          const double target_total_t = std::max(piece_dur_vec.sum(), piece_nums * std::max(0.02, turn_time_min_piece_dt_));
          int refined_piece_nums = std::max(2, static_cast<int>(std::round(target_total_t / std::max(0.03, ts))));
          refined_piece_nums = std::min(refined_piece_nums, max_init_piece_num_);

          auto refined_innerPs = init_innerPs_buf_.leftCols(refined_piece_nums - 1);
          auto refined_dur = init_piece_dur_buf_.head(refined_piece_nums);
          const double dt = target_total_t / refined_piece_nums;
          refined_dur.setConstant(std::max(std::max(0.02, turn_time_min_piece_dt_), dt));

          poly_traj::Trajectory relaxed_traj = relaxed_mjo.getTraj();
          const double relax_total = std::max(1e-6, relaxed_traj.getTotalDuration());
          for (int i = 0; i < refined_piece_nums - 1; ++i)
          {
            const double t_q = std::clamp((i + 1) * dt, 0.0, relax_total);
            refined_innerPs.col(i) = relaxed_traj.getPos(t_q);
            refined_innerPs(2, i) = 0.0;
          }

          if (enable_frontend_time_debug_)
          {
            const double dt_min = refined_dur.minCoeff();
            const double dt_max = refined_dur.maxCoeff();
            const double dt_mean = refined_dur.sum() / std::max(1, refined_piece_nums);
            RCLCPP_INFO(node_->get_logger(),
                        "[FRONTEND_RELAX] enabled scale=%.2f piece_in=%d piece_out=%d relax_total=%.3f out_total=%.3f dt[min/mean/max]=[%.3f/%.3f/%.3f]",
                        std::max(1.0, relaxed_init_time_scale_), piece_nums, refined_piece_nums,
                        relax_total, refined_dur.sum(), dt_min, dt_mean, dt_max);
          }

          initMJO.reset(headState, tailState, refined_piece_nums);
          initMJO.generate(refined_innerPs, refined_dur);
          return;
        }

        if (enable_frontend_time_debug_)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "[FRONTEND_RELAX] disabled, direct init piece_num=%d total_t=%.3f",
                      piece_nums, piece_dur_vec.sum());
        }

        initMJO.reset(headState, tailState, piece_nums);
        initMJO.generate(innerPsView, piece_dur_vec);
      };

      // /* determined or random inner point */
      // if (!flag_randomPolyTraj)
      // {
      //   if (innerPs.cols() != 0)
      //   {
      //     RCLCPP_ERROR(node_->get_logger(), "innerPs.cols() != 0");
      //   }

      //   piece_nums = 1;
      //   piece_dur_vec.resize(1);
      //   piece_dur_vec(0) = init_of_init_totaldur;
      // }
      // else
      // {
      //   Eigen::Vector3d horizen_dir = ((start_pt_planar - local_target_pt_planar).cross(Eigen::Vector3d(0, 0, 1))).normalized();
      //   Eigen::Vector3d vertical_dir = ((start_pt_planar - local_target_pt_planar).cross(horizen_dir)).normalized();
      //   innerPs.resize(3, 1);
      //   innerPs = (start_pt_planar + local_target_pt_planar) / 2 +
      //             (((double)rand()) / RAND_MAX - 0.5) *
      //           (start_pt_planar - local_target_pt_planar).norm() *
      //                 horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
      //             (((double)rand()) / RAND_MAX - 0.5) *
      //           (start_pt_planar - local_target_pt_planar).norm() *
      //                 vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
      //   innerPs.row(2).setZero();

      //   piece_nums = 2;
      //   piece_dur_vec.resize(2);
      //   piece_dur_vec = Eigen::Vector2d(init_of_init_totaldur / 2, init_of_init_totaldur / 2);
      // }

      // /* generate the init of init trajectory */
      // initMJO.reset(headState, tailState, piece_nums);
      // initMJO.generate(innerPs, piece_dur_vec);
      // poly_traj::Trajectory initTraj = initMJO.getTraj();

      // /* generate the real init trajectory */
      // piece_nums = round((headState.col(0) - tailState.col(0)).norm() / pp_.polyTraj_piece_length);
      // if (piece_nums < 2)
      //   piece_nums = 2;
      // double piece_dur = init_of_init_totaldur / (double)piece_nums;
      // piece_dur_vec.resize(piece_nums);
      // piece_dur_vec = Eigen::VectorXd::Constant(piece_nums, ts);
      // innerPs.resize(3, piece_nums - 1);
      // int id = 0;
      // double t_s = piece_dur, t_e = init_of_init_totaldur - piece_dur / 2;
      // for (double t = t_s; t < t_e; t += piece_dur)
      // {
      //   innerPs.col(id++) = initTraj.getPos(t);
      //   innerPs(2, id - 1) = 0.0;
      // }
      // if (id != piece_nums - 1)
      // {
      //   RCLCPP_ERROR(node_->get_logger(), "Should not happen! x_x");
      //   return false;
      // }

        // 是否存在可用的全局参考轨迹：
        // 1) duration 要大于极小阈值（不是空轨迹）
        // 2) global_start_time 要有效（避免未初始化时间戳）
        const bool has_valid_global_ref =
          traj_.global_traj.duration > 1e-3 &&
          traj_.global_traj.global_start_time > 1e-6;

        // 先用起终点直线距离估一个基础段数，后续若有全局参考会再按弧长重估。
      int piece_nums = std::max(2, static_cast<int>(std::round((start_pt_planar - local_target_pt_planar).norm() / pp_.polyTraj_piece_length)));

      if (!has_valid_global_ref)
      {
        // Fallback: no reliable global reference yet, initialize by straight interpolation.
        if (piece_nums > max_init_piece_num_)
        {
          RCLCPP_WARN(node_->get_logger(), "piece_nums=%d exceeds max_init_piece_num=%d, clamp applied", piece_nums, max_init_piece_num_);
          piece_nums = max_init_piece_num_;
        }
        auto innerPs = init_innerPs_buf_.leftCols(piece_nums - 1);
        for (int i = 0; i < piece_nums - 1; ++i)
        {
          const double alpha = static_cast<double>(i + 1) / static_cast<double>(piece_nums);
          innerPs.col(i) = (1.0 - alpha) * start_pt_planar + alpha * local_target_pt_planar;
          innerPs(2, i) = 0.0;
        }

        if (flag_randomPolyTraj)
        {
          for (int i = 0; i < innerPs.cols(); ++i)
          {
            Eigen::Vector3d rand_dir = Eigen::Vector3d::Random();
            rand_dir(2) = 0.0;
            const double nrm = rand_dir.norm();
            if (nrm > 1e-6)
            {
              innerPs.col(i) += (rand_dir / nrm) * 0.2 * ((((double)rand()) / RAND_MAX) - 0.5);
            }
          }
        }

        applyTurnAwareTimeAndGenerate(innerPs, piece_nums);
      }
      else
      {
        // 在全局轨迹坐标系中构造采样时间窗 [t_s, t_e]：
        // 这里统一转换为“相对 global_start_time 的本地时间”，便于后续 getPos(t)。
        double t_s = traj_.global_traj.last_glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
        double t_e = traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
        const double traj_dur = traj_.global_traj.duration;

        // 关键保护 1：把时间窗强制夹紧到 [0, traj_dur]。
        // 防止因为时钟漂移/状态切换导致 t_s、t_e 越界，从而采样出非法点。
        t_s = std::clamp(t_s, 0.0, traj_dur);
        t_e = std::clamp(t_e, 0.0, traj_dur);

        // 关键保护 2：若时间窗退化（t_e <= t_s），先给一个最小窗口(0.5s)尝试恢复。
        if (t_e <= t_s)
        {
          t_e = std::min(traj_dur, t_s + 0.5);
        }

        // 关键保护 3：若仍退化（例如 traj_dur 本身很小），直接回退到整段全局轨迹。
        // 这样一定能保证后续 dt、采样点数量是可计算的。
        if (t_e <= t_s)
        {
          t_s = 0.0;
          t_e = traj_dur;
        }

        // 用时间窗内的轨迹弧长估计 piece_nums：
        // 相比“直线距离估段数”，弧长能反映弯道复杂度，避免控制点自由度不足。
        double arc_len = 0.0;
        Eigen::Vector3d last_p = start_pt_planar;
        constexpr double kArcSampleDt = 0.1;
        for (double t = t_s; t <= t_e + 1e-6; t += kArcSampleDt)
        {
          // 再次 min(t, traj_dur) 是保险做法，避免浮点累加误差越过末端。
          Eigen::Vector3d p = traj_.global_traj.traj.getPos(std::min(t, traj_dur));
          p(2) = 0.0;
          arc_len += (p - last_p).norm();
          last_p = p;
        }
        // 把“采样终点到局部目标”的尾段也计入长度，避免末端低估。
        arc_len += (local_target_pt_planar - last_p).norm();

        piece_nums = std::max(2, static_cast<int>(std::round(arc_len / pp_.polyTraj_piece_length)));
        if (piece_nums > max_init_piece_num_)
        {
          RCLCPP_WARN(node_->get_logger(), "piece_nums=%d exceeds max_init_piece_num=%d, clamp applied", piece_nums, max_init_piece_num_);
          piece_nums = max_init_piece_num_;
        }
        auto innerPs = init_innerPs_buf_.leftCols(piece_nums - 1);

        // 在 [t_s, t_e] 等间隔抽取内部控制点：
        // 注意 piece_nums 段对应 piece_nums-1 个内部点。
        const double dt = (t_e - t_s) / static_cast<double>(piece_nums);
        for (int i = 0; i < piece_nums - 1; ++i)
        {
          // 这里同样做 clamp，保证每个采样时刻都在有效轨迹范围内。
          const double t = std::clamp(t_s + (i + 1) * dt, 0.0, traj_dur);
          innerPs.col(i) = traj_.global_traj.traj.getPos(t);
          innerPs(2, i) = 0.0;
        }

        // Keep tiny random perturbation for deadlock escape, but avoid near-zero normalize instability.
        if (flag_randomPolyTraj)
        {
          for (int i = 0; i < innerPs.cols(); ++i)
          {
            Eigen::Vector3d rand_dir = Eigen::Vector3d::Random();
            rand_dir(2) = 0.0;
            const double nrm = rand_dir.norm();
            if (nrm > 1e-6)
            {
              innerPs.col(i) += (rand_dir / nrm) * 0.2 * ((((double)rand()) / RAND_MAX) - 0.5);
            }
          }
        }

        applyTurnAwareTimeAndGenerate(innerPs, piece_nums);
      }
    }
    else /*** case 2: initialize from previous optimal trajectory ***/
    {
      if (traj_.global_traj.last_glb_t_of_lc_tgt < 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(), "You are initialzing a trajectory from a previous optimal trajectory, but no previous trajectories up to now.");
        return false;
      }

      /* the trajectory time system is a little bit complicated... */
      double passed_t_on_lctraj = node_->now().seconds() - traj_.local_traj.start_time;
      double t_to_lc_end = traj_.local_traj.duration - passed_t_on_lctraj;
      if (t_to_lc_end < 0)
      {
        RCLCPP_INFO(node_->get_logger(), "t_to_lc_end < 0, exit and wait for another call.");
        return false;
      }
      double t_to_lc_tgt = t_to_lc_end +
                           (traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.last_glb_t_of_lc_tgt);
      int piece_nums = ceil((start_pt_planar - local_target_pt_planar).norm() / pp_.polyTraj_piece_length);
      if (piece_nums < 2)
        piece_nums = 2;
      if (piece_nums > max_init_piece_num_)
      {
        RCLCPP_WARN(node_->get_logger(), "piece_nums=%d exceeds max_init_piece_num=%d, clamp applied", piece_nums, max_init_piece_num_);
        piece_nums = max_init_piece_num_;
      }

      Eigen::Matrix3d headState, tailState;
      auto innerPs = init_innerPs_buf_.leftCols(piece_nums - 1);
      auto piece_dur_vec = init_piece_dur_buf_.head(piece_nums);
      piece_dur_vec.setConstant(t_to_lc_tgt / piece_nums);
      headState << start_pt_planar, start_vel_planar, start_acc_planar;
      tailState << local_target_pt_planar, local_target_vel_planar, Eigen::Vector3d::Zero();

      double t = piece_dur_vec(0);
      for (int i = 0; i < piece_nums - 1; ++i)
      {
        if (t < t_to_lc_end)
        {
          innerPs.col(i) = traj_.local_traj.traj.getPos(t + passed_t_on_lctraj);
          innerPs(2, i) = 0.0;
        }
        else if (t <= t_to_lc_tgt)
        {
          double glb_t = t - t_to_lc_end + traj_.global_traj.last_glb_t_of_lc_tgt - traj_.global_traj.global_start_time;
          innerPs.col(i) = traj_.global_traj.traj.getPos(glb_t);
          innerPs(2, i) = 0.0;
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "Should not happen! x_x 0x88 t=%.2f, t_to_lc_end=%.2f, t_to_lc_tgt=%.2f", t, t_to_lc_end, t_to_lc_tgt);
        }

        t += piece_dur_vec(i + 1);
      }

      initMJO.reset(headState, tailState, piece_nums);
      initMJO.generate(innerPs, piece_dur_vec);
    }

    return true;
  }

  void DiffPlannerManager::getLocalTarget(
      const double planning_horizen, const Eigen::Vector3d &start_pt,
      const Eigen::Vector3d &global_end_pt, Eigen::Vector3d &local_target_pos,
      Eigen::Vector3d &local_target_vel, bool &touch_goal)
  {
    Eigen::Vector3d start_pt_planar = start_pt;
    Eigen::Vector3d global_end_pt_planar = global_end_pt;
    start_pt_planar(2) = 0.0;
    global_end_pt_planar(2) = 0.0;

    double t;
    touch_goal = false;

    traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;
    
    double t_step = planning_horizen / 20 / pp_.max_vel_;

    // [核心修改]：引入累加弧长与上一帧点位记录，替换掉原来的直线欧氏距离
    double accumulated_dist = 0.0;
    Eigen::Vector3d last_pos = traj_.global_traj.traj.getPos(traj_.global_traj.glb_t_of_lc_tgt - traj_.global_traj.global_start_time);
    last_pos(2) = 0.0;
    
    // double dist_min = 9999, dist_min_t = 0.0;
    for (t = traj_.global_traj.glb_t_of_lc_tgt;
         t < (traj_.global_traj.global_start_time + traj_.global_traj.duration);
         t += t_step)
    {
      Eigen::Vector3d pos_t = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);
      pos_t(2) = 0.0;
      // double dist = (pos_t - start_pt_planar).norm();

      // [核心修改]：积分计算轨迹曲线的真实弧长
      accumulated_dist += (pos_t - last_pos).norm();
      last_pos = pos_t;

      // if (dist >= planning_horizen)
      // {
      //   local_target_pos = pos_t;
      //   traj_.global_traj.glb_t_of_lc_tgt = t;
      //   break;
      // }
      if (accumulated_dist >= planning_horizen)
      {
        local_target_pos = pos_t;
        traj_.global_traj.glb_t_of_lc_tgt = t;
        break;
      }
    }

    if ((t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5) // Last global point
    {
      local_target_pos = global_end_pt_planar;
      traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
      touch_goal = true;
    }
    local_target_pos(2) = 0.0;

    if ((global_end_pt_planar - local_target_pos).norm() < (pp_.max_vel_ * pp_.max_vel_) / (2 * pp_.max_acc_))
    {
      local_target_vel = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
      local_target_vel(2) = 0.0;
    }
  }

  bool DiffPlannerManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal)
  {
    poly_traj::Trajectory traj = opt.getTraj();
    Eigen::MatrixXd cps = opt.getInitConstraintPoints(getCpsNumPrePiece());
    PtsChk_t pts_to_check;
    bool ret = ploy_traj_opt_->computePointsToCheck(traj, ConstraintPoints::two_thirds_id(cps, touch_goal), pts_to_check);
    if (ret && pts_to_check.size() >= 1 && pts_to_check.back().size() >= 1)
    {
      traj_.setLocalTraj(traj, pts_to_check, node_->now().seconds());
    }

    return ret;
  }

  bool DiffPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    auto ZERO = Eigen::Vector3d::Zero();
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << stop_pos, ZERO, ZERO;
    tailState = headState;
    poly_traj::MinJerkOpt stopMJO;
    stopMJO.reset(headState, tailState, 2);
    stopMJO.generate(stop_pos, Eigen::Vector2d(1.0, 1.0));

    setLocalTrajFromOpt(stopMJO, false);

    return true;
  }

  bool DiffPlannerManager::checkCollision(int drone_id)
  {
    if (traj_.local_traj.start_time < 1e9) // It means my first planning has not started
      return false;
    if (traj_.swarm_traj[drone_id].drone_id != drone_id) // The trajectory is invalid
      return false;

    double my_traj_start_time = traj_.local_traj.start_time;
    double other_traj_start_time = traj_.swarm_traj[drone_id].start_time;

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + traj_.local_traj.duration * 2 / 3,
                       other_traj_start_time + traj_.swarm_traj[drone_id].duration);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((traj_.local_traj.traj.getPos(t - my_traj_start_time) -
           traj_.swarm_traj[drone_id].traj.getPos(t - other_traj_start_time))
              .norm() < (getSwarmClearance() + traj_.swarm_traj[drone_id].des_clearance) )
      {
        return true;
      }
    }

    return false;
  }

  bool DiffPlannerManager::planGlobalTrajWaypoints(
      const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
      const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
      const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {
    Eigen::Vector3d start_pos_planar = start_pos;
    Eigen::Vector3d start_vel_planar = start_vel;
    Eigen::Vector3d start_acc_planar = start_acc;
    Eigen::Vector3d end_vel_planar = end_vel;
    Eigen::Vector3d end_acc_planar = end_acc;
    start_pos_planar(2) = 0.0;
    start_vel_planar(2) = 0.0;
    start_acc_planar(2) = 0.0;
    end_vel_planar(2) = 0.0;
    end_acc_planar(2) = 0.0;

    std::vector<Eigen::Vector3d> planar_waypoints = waypoints;
    for (auto &wp : planar_waypoints)
    {
      wp(2) = 0.0;
    }

    auto computePathGeometry = [&](const std::vector<Eigen::Vector3d> &wps,
                                   double &total_len,
                                   double &max_seg,
                                   double &max_turn_deg)
    {
      total_len = 0.0;
      max_seg = 0.0;
      max_turn_deg = 0.0;
      if (wps.empty())
      {
        return;
      }

      std::vector<Eigen::Vector3d> knots;
      knots.reserve(wps.size() + 1);
      knots.push_back(start_pos_planar);
      for (const auto &wp : wps)
      {
        knots.push_back(wp);
      }

      for (size_t i = 1; i < knots.size(); ++i)
      {
        const double seg = (knots[i] - knots[i - 1]).norm();
        total_len += seg;
        max_seg = std::max(max_seg, seg);
      }

      for (size_t i = 1; i + 1 < knots.size(); ++i)
      {
        Eigen::Vector3d v1 = knots[i] - knots[i - 1];
        Eigen::Vector3d v2 = knots[i + 1] - knots[i];
        const double n1 = v1.norm();
        const double n2 = v2.norm();
        if (n1 > 1e-6 && n2 > 1e-6)
        {
          const double c = std::clamp(v1.dot(v2) / (n1 * n2), -1.0, 1.0);
          const double ang_deg = std::acos(c) * 180.0 / M_PI;
          max_turn_deg = std::max(max_turn_deg, ang_deg);
        }
      }
    };

    // Sanitize path knots before MINCO:
    // 1) remove duplicated start waypoint,
    // 2) remove consecutive near-duplicate waypoints,
    // 3) downsample long lists while preserving the final goal.
    const double wp_eps = std::max(1e-3, grid_map_->getResolution() * 0.3);
    const double wp_start_eps = std::max(wp_eps, grid_map_->getResolution() * 1.2);
    std::vector<Eigen::Vector3d> filtered_waypoints;
    filtered_waypoints.reserve(planar_waypoints.size());
    for (const auto &wp : planar_waypoints)
    {
      if (filtered_waypoints.empty() && (wp - start_pos_planar).norm() < wp_start_eps)
      {
        continue;
      }

      if (!filtered_waypoints.empty() && (wp - filtered_waypoints.back()).norm() < wp_eps)
      {
        continue;
      }

      filtered_waypoints.push_back(wp);
    }

    if (filtered_waypoints.empty())
    {
      RCLCPP_ERROR(node_->get_logger(), "All waypoints were filtered out (possibly duplicated start/goal). start=(%.3f,%.3f)",
                   start_pos_planar(0), start_pos_planar(1));
      return false;
    }

    if ((filtered_waypoints.back() - start_pos_planar).norm() < wp_eps)
    {
      RCLCPP_WARN(node_->get_logger(), "Global target is too close to start point after filtering.");
      return false;
    }

    std::vector<Eigen::Vector3d> used_waypoints = filtered_waypoints;
    if (static_cast<int>(used_waypoints.size()) > max_global_waypoint_num_)
    {
      std::vector<Eigen::Vector3d> downsampled;
      downsampled.reserve(max_global_waypoint_num_);
      const int n = static_cast<int>(used_waypoints.size());
      const int m = max_global_waypoint_num_;
      for (int i = 0; i < m; ++i)
      {
        const int idx = static_cast<int>(std::llround((static_cast<double>(i) * (n - 1)) / std::max(1, m - 1)));
        downsampled.push_back(used_waypoints[std::clamp(idx, 0, n - 1)]);
      }

      // Remove possible duplicates introduced by rounding.
      std::vector<Eigen::Vector3d> compacted;
      compacted.reserve(downsampled.size());
      for (const auto &wp : downsampled)
      {
        if (!compacted.empty() && (wp - compacted.back()).norm() < wp_eps)
        {
          continue;
        }
        compacted.push_back(wp);
      }

      used_waypoints = compacted;
      RCLCPP_WARN(node_->get_logger(),
                  "Global waypoints reduced %d -> %d (max=%d) with endpoint-preserving downsampling.",
                  n, static_cast<int>(used_waypoints.size()), max_global_waypoint_num_);
    }

    if (enable_frontend_time_debug_)
    {
      double raw_total_len = 0.0, raw_max_seg = 0.0, raw_max_turn_deg = 0.0;
      computePathGeometry(planar_waypoints, raw_total_len, raw_max_seg, raw_max_turn_deg);
      double used_total_len = 0.0, used_max_seg = 0.0, used_max_turn_deg = 0.0;
      computePathGeometry(used_waypoints, used_total_len, used_max_seg, used_max_turn_deg);
      RCLCPP_WARN(node_->get_logger(),
                  "[GLOBAL_GEOM] wps raw=%zu used=%zu len_raw=%.2f len_used=%.2f max_seg_raw=%.2f max_seg_used=%.2f max_turn_raw=%.1fdeg max_turn_used=%.1fdeg",
                  planar_waypoints.size(), used_waypoints.size(),
                  raw_total_len, used_total_len,
                  raw_max_seg, used_max_seg,
                  raw_max_turn_deg, used_max_turn_deg);
    }

    if (!use_real_start_state_for_global_)
    {
      start_vel_planar.setZero();
      start_acc_planar.setZero();
    }

    poly_traj::MinJerkOpt globalMJO;
    Eigen::Matrix<double, 3, 3> headState, tailState;
    headState << start_pos_planar, start_vel_planar, start_acc_planar;
    tailState << used_waypoints.back(), end_vel_planar, end_acc_planar;
    const int wp_used = static_cast<int>(used_waypoints.size());

    if (wp_used > 1)
    {
      auto innerPts = global_innerPts_buf_.leftCols(wp_used - 1);
      for (int i = 0; i < wp_used - 1; ++i)
      {
        innerPts.col(i) = used_waypoints[i];
      }
      globalMJO.reset(headState, tailState, wp_used);

      double des_vel = pp_.max_vel_ / 1.5;
      auto time_vec = global_time_vec_buf_.head(wp_used);

      for (int j = 0; j < 2; ++j)
      {
        for (int i = 0; i < wp_used; ++i)
        {
          const Eigen::Vector3d seg_from = (i == 0) ? start_pos_planar : used_waypoints[i - 1];
          const Eigen::Vector3d seg_to = used_waypoints[i];
          double dist = (seg_to - seg_from).norm();
          const double terrain_speed_scale = computeUphillSpeedScale(seg_from, seg_to);
          const double launch_boost_scale =
              (i == 0) ? computeLaunchBoostScale(seg_from, seg_to, start_vel_planar) : 1.0;
          const double seg_des_vel =
              std::max(0.2, des_vel * terrain_speed_scale * launch_boost_scale);

          Eigen::Vector3d dir_pre, dir_next;
          Eigen::Vector3d segment_vec = seg_to - seg_from;
        
          double turn_time = 0.0;
          if (segment_vec.norm() > 1e-4)
          {
            dir_next = segment_vec.normalized();
            if (i == 0)
            {
              dir_pre = (start_vel_planar.norm() > 0.1) ? start_vel_planar.normalized() : dir_next;
            }
            else
            {
              Eigen::Vector3d pre_segment_vec = (i == 1) ? (used_waypoints[0] - start_pos_planar)
                                                         : (used_waypoints[i - 1] - used_waypoints[i - 2]);
              dir_pre = (pre_segment_vec.norm() > 1e-4) ? pre_segment_vec.normalized() : dir_next;
            }

            double delta_yaw = acos(std::clamp(dir_pre.dot(dir_next), -1.0, 1.0));
            turn_time = delta_yaw / (pp_.max_vel_ / 0.5);
          }

          time_vec(i) = dist / seg_des_vel + turn_time;

          if (std::isnan(time_vec(i)) || time_vec(i) < 0.1)
          {
            time_vec(i) = 0.1;
          }
        }

        globalMJO.generate(innerPts, time_vec);

        if (globalMJO.getTraj().getMaxVelRate() < pp_.max_vel_ ||
            start_vel_planar.norm() > pp_.max_vel_ ||
            end_vel_planar.norm() > pp_.max_vel_)
        {
          break;
        }

        if (j == 2)
        {
          RCLCPP_WARN(node_->get_logger(), "Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
          cout << "headState=" << endl
               << headState << endl;
          cout << "tailState=" << endl
               << tailState << endl;
        }

        des_vel /= 1.5;
      }
    }
    else if (wp_used == 1)
    {
      // Degenerate case after filtering/downsampling: keep a simple 2-piece trajectory.
      auto innerPts = global_innerPts_buf_.leftCols(1);
      innerPts.col(0) = 0.5 * (start_pos_planar + used_waypoints.front());
      globalMJO.reset(headState, tailState, 2);

      auto time_vec = global_time_vec_buf_.head(2);
      const double terrain_speed_scale = computeUphillSpeedScale(start_pos_planar, used_waypoints.front());
      const double launch_boost_scale = computeLaunchBoostScale(start_pos_planar, used_waypoints.front(), start_vel_planar);
      const double des_vel = std::max(pp_.max_vel_ / 1.5 * terrain_speed_scale * launch_boost_scale, 0.2);
      const double total_dist = (used_waypoints.front() - start_pos_planar).norm();
      const double total_t = std::max(0.2, total_dist / des_vel);
      time_vec(0) = std::max(0.1, total_t * 0.5);
      time_vec(1) = std::max(0.1, total_t * 0.5);
      globalMJO.generate(innerPts, time_vec);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "waypoint_num too small for global planning: %d", wp_used);
      return false;
    }

    auto time_now = node_->now();
    traj_.setGlobalTraj(globalMJO.getTraj(), time_now.seconds());

    if (enable_frontend_time_debug_)
    {
      const auto traj_dbg = globalMJO.getTraj();
      const double dur = traj_dbg.getTotalDuration();
      if (dur > 1e-4)
      {
        const double dt = 0.1;
        double max_heading_jump_deg = 0.0;
        double max_kappa = 0.0;
        bool have_prev = false;
        Eigen::Vector2d prev_dir(1.0, 0.0);

        for (double t = 0.0; t <= dur + 1e-6; t += dt)
        {
          Eigen::Vector3d vel = traj_dbg.getVel(std::min(t, dur));
          Eigen::Vector2d v2(vel(0), vel(1));
          const double spd = v2.norm();
          if (spd < 1e-3)
          {
            continue;
          }

          Eigen::Vector2d dir = v2 / spd;
          if (have_prev)
          {
            const double c = std::clamp(prev_dir.dot(dir), -1.0, 1.0);
            const double d_yaw = std::acos(c);
            max_heading_jump_deg = std::max(max_heading_jump_deg, d_yaw * 180.0 / M_PI);
            max_kappa = std::max(max_kappa, d_yaw / std::max(1e-3, spd * dt));
          }
          prev_dir = dir;
          have_prev = true;
        }

        RCLCPP_WARN(node_->get_logger(),
                    "[GLOBAL_TRAJ] dur=%.2f max_heading_jump=%.1fdeg(%.1fdeg/%.1fs) approx_max_kappa=%.3f",
                    dur, max_heading_jump_deg, max_heading_jump_deg, dt, max_kappa);
      }
    }

    return true;
  }

  std::vector<Eigen::Vector3d> DiffPlannerManager::pruneAstarPath(const std::vector<Eigen::Vector3d> &astar_path)
  {
    if (astar_path.size() <= 2)
    {
      return astar_path;
    }

    std::vector<Eigen::Vector3d> path = astar_path;
    for (auto &p : path)
    {
      p(2) = 0.0;
    }

    std::vector<Eigen::Vector3d> pruned_path;
    pruned_path.reserve(path.size());
    pruned_path.push_back(path.front());

    int current_idx = 0;
    const int target_idx = static_cast<int>(path.size()) - 1;
    const double max_jump_len = std::max(pp_.polyTraj_piece_length * 2.0, grid_map_->getResolution() * 6.0);
    const double max_turn_deg_in_prune = 120.0;
    double kept_max_jump = 0.0;

    while (current_idx < target_idx)
    {
      int visible_idx = current_idx + 1;

      for (int i = target_idx; i > current_idx + 1; --i)
      {
        const double jump_len = (path[i] - path[current_idx]).norm();
        if (jump_len > max_jump_len)
        {
          continue;
        }

        // Reject candidates that create extreme back-turning after pruning.
        if (pruned_path.size() >= 2)
        {
          const Eigen::Vector3d &p_prev = pruned_path[pruned_path.size() - 2];
          const Eigen::Vector3d &p_cur = path[current_idx];
          const Eigen::Vector3d &p_nxt = path[i];
          Eigen::Vector3d v1 = p_cur - p_prev;
          Eigen::Vector3d v2 = p_nxt - p_cur;
          const double n1 = v1.norm();
          const double n2 = v2.norm();
          if (n1 > 1e-6 && n2 > 1e-6)
          {
            const double c = std::clamp(v1.dot(v2) / (n1 * n2), -1.0, 1.0);
            const double turn_deg = std::acos(c) * 180.0 / M_PI;
            if (turn_deg > max_turn_deg_in_prune)
            {
              continue;
            }
          }
        }

        if (isLineOfSightFree(path[current_idx], path[i]))
        {
          visible_idx = i;
          break;
        }
      }

      if (visible_idx == current_idx)
      {
        ++visible_idx;
      }

      pruned_path.push_back(path[visible_idx]);
      kept_max_jump = std::max(kept_max_jump, (path[visible_idx] - path[current_idx]).norm());
      current_idx = visible_idx;
    }

    // Fallback: if pruning is too aggressive, keep a shape-preserving subsample.
    if (path.size() >= 6)
    {
      const double keep_ratio_now = static_cast<double>(pruned_path.size()) / static_cast<double>(path.size());
      if (keep_ratio_now < 0.25 || pruned_path.size() < 4)
      {
        std::vector<Eigen::Vector3d> fallback;
        const int target_num = std::max(4, static_cast<int>(std::ceil(path.size() * 0.30)));
        const int stride = std::max(1, static_cast<int>(std::floor(static_cast<double>(path.size() - 1) / std::max(1, target_num - 1))));
        fallback.reserve(target_num + 1);
        fallback.push_back(path.front());
        for (int idx = stride; idx < target_idx; idx += stride)
        {
          fallback.push_back(path[idx]);
        }
        if ((fallback.back() - path.back()).norm() > 1e-6)
        {
          fallback.push_back(path.back());
        }
        pruned_path.swap(fallback);
      }
    }

    if (!path.empty())
    {
      const double keep_ratio = static_cast<double>(pruned_path.size()) / static_cast<double>(path.size());
      if (enable_frontend_time_debug_)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "[PRUNE_ASTAR] raw=%zu pruned=%zu keep_ratio=%.2f max_jump=%.2f limit=%.2f turn_limit=%.1fdeg",
                    path.size(), pruned_path.size(), keep_ratio, kept_max_jump, max_jump_len, max_turn_deg_in_prune);
      }
    }

    return pruned_path;
  }

  bool DiffPlannerManager::isLineOfSightFree(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2)
  {
    Eigen::Vector3d pt1 = p1;
    Eigen::Vector3d pt2 = p2;
    pt1(2) = 0.0;
    pt2(2) = 0.0;

    Eigen::Vector3d diff = pt2 - pt1;
    const double dist = diff.norm();
    if (dist < 1e-6)
    {
      return true;
    }

    const double step_size = std::max(1e-3, grid_map_->getResolution() * 0.5);
    const int steps = std::max(1, static_cast<int>(std::ceil(dist / step_size)));
    const Eigen::Vector3d dir = diff / dist;
    Eigen::Vector3d normal(-dir(1), dir(0), 0.0);
    const double side_offset = grid_map_->getResolution() * 0.3;
    bool has_prev_height = false;
    double prev_height = 0.0;

    for (int i = 0; i <= steps; ++i)
    {
      Eigen::Vector3d center_pt = pt1 + dir * (i * step_size);
      center_pt(2) = 0.0;

      Eigen::Vector3d check_pts[3] = {
          center_pt,
          center_pt + normal * side_offset,
          center_pt - normal * side_offset,
      };

      for (const auto &check_pt : check_pts)
      {
        const double z = queryTerrainHeight(check_pt(0), check_pt(1));
        if (z == UNKNOWN_HEIGHT)
        {
          return false;
        }

        if (has_prev_height)
        {
          const double dz = z - prev_height;
          if (dz > max_step_up_height_ || dz < -max_step_down_height_)
          {
            return false;
          }
        }
        prev_height = z;
        has_prev_height = true;

        // getInflateOccupancy() returns occupancy flags/counts, not just 0/1.
        // Any non-zero value (including -1 virtual wall) is treated as blocked.
        const int occ = grid_map_->getInflateOccupancy(check_pt);
        if (occ != 0)
        {
          return false;
        }
      }
    }

    return true;
  }

  

} // namespace diff_planner
