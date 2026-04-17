#include "optimizer/poly_traj_optimizer.h"

using namespace std;

#define VERBOSE_OUTPUT false
#define PRINTF_COND(STR, ...) \
  if (VERBOSE_OUTPUT)         \
  printf(STR, __VA_ARGS__)

#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("traj_opt"), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(rclcpp::get_logger("traj_opt"), __VA_ARGS__)
#define ROS_WARN_COND(COND, ...) \
  do                             \
  {                              \
    if (COND)                    \
    {                            \
      RCLCPP_WARN(rclcpp::get_logger("traj_opt"), __VA_ARGS__); \
    }                            \
  } while (0)
#define ROS_ERROR_COND(COND, ...) \
  do                              \
  {                               \
    if (COND)                     \
    {                             \
      RCLCPP_ERROR(rclcpp::get_logger("traj_opt"), __VA_ARGS__); \
    }                             \
  } while (0)
#define ROS_WARN_STREAM(MSG) RCLCPP_WARN_STREAM(rclcpp::get_logger("traj_opt"), MSG)

namespace diff_planner
{
  bool PolyTrajOptimizer::findNearbyFreeAstarEndpoint(const Eigen::Vector3d &raw_pt,
                                                      const Eigen::Vector3d &ref_pt,
                                                      Eigen::Vector3d &adjusted_pt) const
  {
    adjusted_pt = raw_pt;
    adjusted_pt(2) = 0.0;
    if (!grid_map_)
    {
      return false;
    }

    if (grid_map_->getInflateOccupancy(adjusted_pt) == 0)
    {
      return true;
    }

    const double res = std::max(0.05, grid_map_->getResolution());
    Eigen::Vector3d dir = ref_pt - raw_pt;
    dir(2) = 0.0;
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
    for (double r = res; r <= 1.0; r += res)
    {
      for (int k = 0; k < 24; ++k)
      {
        const double ang = (2.0 * M_PI * static_cast<double>(k)) / 24.0;
        Eigen::Vector3d q = adjusted_pt;
        q.x() += r * std::cos(ang);
        q.y() += r * std::sin(ang);
        q.z() = 0.0;
        if (grid_map_->getInflateOccupancy(q) != 0)
        {
          continue;
        }

        const Eigen::Vector3d delta = q - raw_pt;
        const double delta_norm = delta.head<2>().norm();
        const double align = delta_norm > 1e-3 ? delta.normalized().dot(dir) : 0.0;
        const double score = 0.3 * align - delta_norm;
        if (!found || score > best_score)
        {
          best_score = score;
          adjusted_pt = q;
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

  static Eigen::Vector3d normalizedPlanarDirection(const Eigen::Vector3d &dir)
  {
    Eigen::Vector3d planar_dir = dir;
    planar_dir(2) = 0.0;
    const double norm = planar_dir.norm();
    if (norm < 1e-6)
    {
      return Eigen::Vector3d::UnitX();
    }
    return planar_dir / norm;
  }

  /* main planning API */
  bool PolyTrajOptimizer::optimizeTrajectory(
      const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
      const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
      double &final_cost)
  {
    if (initInnerPts.cols() != (initT.size() - 1))
    {
      ROS_ERROR("initInnerPts.cols() != (initT.size()-1)");
      return false;
    }

    // Preparision 1: Some mise params
    rclcpp::Clock clock;
    double t0 = clock.now().seconds(), t1 = 0.0, t2 = 0.0;
    int restart_nums = 0, rebound_times = 0;
    bool flag_force_return, flag_still_unsafe, flag_success, flag_swarm_too_close;
    multitopology_data_.initial_obstacles_avoided = false;
    wei_swarm_mod_ = wei_swarm_;

    // Preparision 2: Trajectory related params
    t_now_ = clock.now().seconds();
    piece_num_ = initT.size();
    jerkOpt_.reset(iniState, finState, piece_num_);
    variable_num_ = 4 * (piece_num_ - 1) + 1;
    double x_init[variable_num_];
    memcpy(x_init, initInnerPts.data(), initInnerPts.size() * sizeof(x_init[0]));
    Eigen::Map<Eigen::VectorXd> Vt(x_init + initInnerPts.size(), initT.size());
    RealT2VirtualT(initT, Vt);
    min_ellip_dist2_.resize(swarm_trajs_->size());

    // Preparision 3: LBFGS related params
    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.min_step = 1e-32;
    // lbfgs_params.abs_curv_cond = 0;
    lbfgs_params.past = 3;
    lbfgs_params.delta = 1.0e-2;
    int solve_round = 0;
    do
    {
      ++solve_round;
      /* ---------- prepare ---------- */
      iter_num_ = 0;
      flag_force_return = false;
      force_stop_type_ = DONT_STOP;
      flag_still_unsafe = false;
      flag_success = false;
      flag_swarm_too_close = false;
      penalty_diag_stats_.reset();

      /* ---------- optimize ---------- */
      t1 = clock.now().seconds();
      int result = lbfgs::lbfgs_optimize(
          variable_num_,
          x_init,
          &final_cost,
          PolyTrajOptimizer::costFunctionCallback,
          NULL,
          PolyTrajOptimizer::earlyExitCallback,
          this,
          &lbfgs_params);

      t2 = clock.now().seconds();
      double time_ms = (t2 - t1) * 1000;
      double total_time_ms = (t2 - t0) * 1000;

      /* ---------- get result and check collision ---------- */
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        flag_force_return = false;

        /* double check: fine collision check */
        CHK_RET fine_ret = CHK_RET::ERR;
        std::vector<std::pair<int, int>> segments_nouse;
        for (size_t i = 0; i < swarm_trajs_->size(); ++i)
        {
          flag_swarm_too_close |= min_ellip_dist2_[i] < pow((swarm_clearance_ + swarm_trajs_->at(i).des_clearance) * 1.25, 2);
        }
        if (!flag_swarm_too_close)
        {
          if (!checkDynamicFeasibility(jerkOpt_))
          {
            // If infeasible, flag for another optimization attempt
            flag_still_unsafe = true;
            restart_nums++;
            ROS_WARN("[OPT_DEBUG] round=%d result=%d(%s): dynamic feasibility failed, restart=%d, cost=%.6f", solve_round, result, lbfgs::lbfgs_strerror(result), restart_nums, final_cost);
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f, Dynamic feasibility failed, keep optimizing\n\033[0m", iter_num_, time_ms);
          }
          else if ((fine_ret = finelyCheckAndSetConstraintPoints(segments_nouse, jerkOpt_, false)) == CHK_RET::OBS_FREE)
          {

            flag_success = true;
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms, total_time_ms, final_cost);
          }
          else
          {
            // A not-blank return value means collision to obstales
            flag_still_unsafe = true;
            restart_nums++;
            ROS_WARN("[OPT_DEBUG] round=%d result=%d(%s): fine check failed, chk_ret=%d, restart=%d, cost=%.6f", solve_round, result, lbfgs::lbfgs_strerror(result), static_cast<int>(fine_ret), restart_nums, final_cost);
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f, fine check collided, keep optimizing\n\033[0m", iter_num_, time_ms);
          }
        }
        else
        {
          PRINTF_COND("Swarm clearance not satisfied, keep optimizing. iter=%d,time(ms)=%5.3f, wei_swarm_mod_=%f\n", iter_num_, time_ms, wei_swarm_mod_);
          flag_still_unsafe = true;
          restart_nums++;
          ROS_WARN("[OPT_DEBUG] round=%d result=%d(%s): swarm too close, restart=%d, wei_swarm_mod=%.3f, cost=%.6f", solve_round, result, lbfgs::lbfgs_strerror(result), restart_nums, wei_swarm_mod_, final_cost);
          wei_swarm_mod_ *= 2;
        }
      }
      else if (result == lbfgs::LBFGSERR_CANCELED)
      {
        flag_force_return = true;
        rebound_times++;
        ROS_WARN("[OPT_DEBUG] round=%d result=%d(%s): canceled by callback, rebound_times=%d, force_stop_type=%d, cost=%.6f", solve_round, result, lbfgs::lbfgs_strerror(result), rebound_times, static_cast<int>(force_stop_type_), final_cost);
        PRINTF_COND("iter=%d, time(ms)=%f, rebound\n", iter_num_, time_ms);
      }
      else
      {
        PRINTF_COND("iter=%d, time(ms)=%f, error\n", iter_num_, time_ms);
        ROS_WARN("[OPT_DEBUG] round=%d result=%d(%s): solver error, restart=%d, rebound=%d, force_stop_type=%d, cost=%.6f", solve_round, result, lbfgs::lbfgs_strerror(result), restart_nums, rebound_times, static_cast<int>(force_stop_type_), final_cost);
        ROS_WARN_COND(VERBOSE_OUTPUT, "Solver error. Return = %d, %s. Skip this planning.", result, lbfgs::lbfgs_strerror(result));
      }

      ROS_WARN("[OPT_DIAG] round=%d hits{obs=%d soft=%d swarm=%d dyn=%d yaw=%d} clamps{obs=%d soft=%d swarm=%d dyn=%d yaw=%d} max_raw{obs=%.3f soft=%.3f swarm=%.3f dyn=%.3f yaw=%.3f}",
               solve_round,
               penalty_diag_stats_.obs_hit,
               penalty_diag_stats_.obs_soft_hit,
               penalty_diag_stats_.swarm_hit,
               penalty_diag_stats_.dyn_hit,
               penalty_diag_stats_.yaw_hit,
               penalty_diag_stats_.obs_clamp,
               penalty_diag_stats_.obs_soft_clamp,
               penalty_diag_stats_.swarm_clamp,
               penalty_diag_stats_.dyn_clamp,
               penalty_diag_stats_.yaw_clamp,
               penalty_diag_stats_.obs_max_raw,
               penalty_diag_stats_.obs_soft_max_raw,
               penalty_diag_stats_.swarm_max_raw,
               penalty_diag_stats_.dyn_max_raw,
               penalty_diag_stats_.yaw_max_raw);

    } while ((flag_still_unsafe && restart_nums < std::max(1, max_restart_round_)) ||
             (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

    if (!flag_success)
    {
      ROS_WARN("[OPT_DEBUG] optimizeTrajectory failed after %d rounds. restart_nums=%d, rebound_times=%d, force_stop_type=%d", solve_round, restart_nums, rebound_times, static_cast<int>(force_stop_type_));
    }

    return flag_success;
  }
  bool PolyTrajOptimizer::checkDynamicFeasibility(const poly_traj::MinJerkOpt &pt_data)
  {
    poly_traj::Trajectory traj = pt_data.getTraj();
    Eigen::VectorXd durations = traj.getDurations();
    const double RES = grid_map_->getResolution(), RES_2 = RES / 2;
    double t_step = min(RES / max_vel_, durations.minCoeff() / max(cps_num_prePiece_, 1) / 1.5);
    double traj_duration = traj.getTotalDuration();

    // Iterate through the trajectory duration with the specified time step
    for (double t = 0.0; t < traj_duration; t += t_step)
    {
      // Check velocity constraint
      Eigen::Vector3d pos = traj.getPos(t);
      Eigen::Vector3d vel = traj.getVel(t);
      const double max_vel_local = terrainVelocityLimitAtPosition(pos, vel);
      if (vel.norm() > max_vel_local + vel_tolerance_)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: velocity limit exceeded at t="
                        << t << ", |v|=" << vel.norm() << " > " << max_vel_local + vel_tolerance_);
        return false; // Violation found
      }

      // Check acceleration constraint
      Eigen::Vector3d acc = traj.getAcc(t);
      if (acc.norm() > max_acc_ + acc_tolerance_)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: acceleration limit exceeded at t="
                        << t << ", |a|=" << acc.norm() << " > " << max_acc_ + 1.0);
        return false; // Violation found
      }
    }

    // Check the very last point
    Eigen::Vector3d vel_end = traj.getVel(traj_duration);
    const Eigen::Vector3d pos_end = traj.getPos(traj_duration);
    const double max_vel_end = terrainVelocityLimitAtPosition(pos_end, vel_end);
    if (vel_end.norm() > max_vel_end + vel_tolerance_)
    {
      ROS_WARN_STREAM("Dynamic feasibility check failed: velocity limit exceeded at the end of trajectory.");
      return false;
    }
    Eigen::Vector3d acc_end = traj.getAcc(traj_duration);
    if (acc_end.norm() > max_acc_ + acc_tolerance_)
    {
      ROS_WARN_STREAM("Dynamic feasibility check failed: acceleration limit exceeded at the end of trajectory.");
      return false;
    }

    return true; // Trajectory is feasible
  }
  bool PolyTrajOptimizer::computePointsToCheck(
      poly_traj::Trajectory &traj,
      int id_cps_end, PtsChk_t &pts_check)
  {
    pts_check.clear();
    pts_check.resize(id_cps_end);
    const double RES = grid_map_->getResolution(), RES_2 = RES / 2;
    Eigen::VectorXd durations = traj.getDurations();
    Eigen::VectorXd t_seg_start(durations.size() + 1);
    t_seg_start(0) = 0;
    for (int i = 0; i < durations.size(); ++i)
      t_seg_start(i + 1) = t_seg_start(i) + durations(i);
    const double DURATION = durations.sum();
    double t = 0.0, t_step = min(RES / max_vel_, durations.minCoeff() / max(cps_num_prePiece_, 1) / 1.5);
    Eigen::Vector3d pt_last = traj.getPos(0.0);
    // pts_check[0].push_back(pt_last);
    int id_cps_curr = 0, id_piece_curr = 0;

    while (true)
    {
      if (t > DURATION)
      {
        if (touch_goal_ && pts_check.size() > 0)
        {
          while (pts_check.back().size() == 0)
          {
            pts_check.pop_back();
          }

          if (pts_check.size() <= 0)
          {
            ROS_ERROR("Failed to get points list to check (0x02). pts_check.size()=%d", (int)pts_check.size());
            return false;
          }
          else
          {
            return true;
          }
        }
        else
        {
          ROS_ERROR("Failed to get points list to check (0x01). touch_goal_=%d, pts_check.size()=%d", touch_goal_, (int)pts_check.size());
          pts_check.clear();
          return false;
        }
      }

      const double next_t_stp = t_seg_start(id_piece_curr) + durations(id_piece_curr) / cps_num_prePiece_ * ((id_cps_curr + 1) - cps_num_prePiece_ * id_piece_curr);
      if (t >= next_t_stp)
      {
        if (id_cps_curr + 1 >= cps_num_prePiece_ * (id_piece_curr + 1))
        {
          ++id_piece_curr;
        }
        if (++id_cps_curr >= id_cps_end)
        {
          break;
        }
      }

      Eigen::Vector3d pt = traj.getPos(t);
      if (t < 1e-5 || pts_check[id_cps_curr].size() == 0 || (pt - pt_last).cwiseAbs().maxCoeff() > RES_2)
      {
        pts_check[id_cps_curr].emplace_back(std::pair<double, Eigen::Vector3d>(t, pt));
        pt_last = pt;
      }

      t += t_step;
    }

    return true;
  }

  /* check collision and set {p,v} pairs to constrain points */
  PolyTrajOptimizer::CHK_RET PolyTrajOptimizer::finelyCheckAndSetConstraintPoints(
      std::vector<std::pair<int, int>> &segments,
      const poly_traj::MinJerkOpt &pt_data,
      const bool flag_first_init /*= true*/)
  {

    Eigen::MatrixXd init_points = pt_data.getInitConstraintPoints(cps_num_prePiece_);
    poly_traj::Trajectory traj = pt_data.getTraj();

    if (flag_first_init)
    {
      cps_.resize_cp(init_points.cols());
      cps_.points = init_points;
    }

    /*** Segment the initial trajectory according to obstacles ***/
    vector<std::pair<int, int>> segment_ids;
    constexpr int ENOUGH_INTERVAL = 2;
    int in_id = -1, out_id = -1;
    int same_occ_state_times = ENOUGH_INTERVAL + 1;
    bool occ, last_occ = false;
    bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
    int i_end = ConstraintPoints::two_thirds_id(init_points, touch_goal_); // only check closed 2/3 points.

    PtsChk_t pts_check;
    if (!computePointsToCheck(traj, i_end, pts_check))
    {
      return CHK_RET::ERR;
    }

    for (int i = 0; i < i_end; ++i)
    {
      for (size_t j = 0; j < pts_check[i].size(); ++j)
      {
        occ = grid_map_->getInflateOccupancy(pts_check[i][j].second);

        if (occ && !last_occ)
        {
          if (same_occ_state_times > ENOUGH_INTERVAL || i == 0)
          {
            in_id = i;
            flag_got_start = true;
          }
          same_occ_state_times = 0;
          flag_got_end_maybe = false; // terminate in advance
        }
        else if (!occ && last_occ)
        {
          out_id = i + 1;
          flag_got_end_maybe = true;
          same_occ_state_times = 0;
        }
        else
        {
          ++same_occ_state_times;
        }

        if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || (i == i_end - 1)))
        {
          flag_got_end_maybe = false;
          flag_got_end = true;
        }

        last_occ = occ;

        if (flag_got_start && flag_got_end)
        {
          flag_got_start = false;
          flag_got_end = false;
          if (in_id < 0 || out_id < 0)
          {
            ROS_ERROR("Should not happen! in_id=%d, out_id=%d", in_id, out_id);
            return CHK_RET::ERR;
          }
          segment_ids.push_back(std::pair<int, int>(in_id, out_id));
        }
      }
    }

    /* Collision free and return in advance */
    if (segment_ids.size() == 0)
    {
      latest_a_star_paths_.clear();
      return CHK_RET::OBS_FREE;
    }

    /*** a star search ***/
    vector<vector<Eigen::Vector3d>> a_star_pathes;
    auto losVisible = [this](const Eigen::Vector3d &a, const Eigen::Vector3d &b) -> bool
    {
      Eigen::Vector3d d = b - a;
      const double dist = d.norm();
      if (dist < 1e-6)
        return true;
      const double step = std::max(1e-3, grid_map_->getResolution() * 0.5);
      const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
      d /= dist;
      for (int k = 0; k <= n; ++k)
      {
        Eigen::Vector3d p = a + d * (k * step);
        if (grid_map_->getInflateOccupancy(p) != 0)
          return false;
      }
      return true;
    };
    auto losDownsample = [&losVisible](const vector<Eigen::Vector3d> &path) -> vector<Eigen::Vector3d>
    {
      if (path.size() <= 2)
        return path;
      vector<Eigen::Vector3d> out;
      out.reserve(path.size());
      int curr = 0;
      out.push_back(path.front());
      while (curr < static_cast<int>(path.size()) - 1)
      {
        int vis = curr + 1;
        for (int i = static_cast<int>(path.size()) - 1; i > curr + 1; --i)
        {
          if (losVisible(path[curr], path[i]))
          {
            vis = i;
            break;
          }
        }
        out.push_back(path[vis]);
        curr = vis;
      }
      return out;
    };
    for (size_t i = 0; i < segment_ids.size(); ++i)
    {
      // Search from back to head
      int in_idx = segment_ids[i].second;
      int out_idx = segment_ids[i].first;

      // Expand endpoints along the trajectory to guarantee they are in free space
      while (in_idx < init_points.cols() - 1 && grid_map_->getInflateOccupancy(init_points.col(in_idx)) == 1) {
          in_idx++;
      }
      while (out_idx > 0 && grid_map_->getInflateOccupancy(init_points.col(out_idx)) == 1) {
          out_idx--;
      }
      
      // Update segment_ids so constraints are placed correctly
      segment_ids[i].second = in_idx;
      segment_ids[i].first = out_idx;

      Eigen::Vector3d in(init_points.col(in_idx)), out(init_points.col(out_idx));
      findNearbyFreeAstarEndpoint(in, out, in);
      findNearbyFreeAstarEndpoint(out, in, out);
      ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
      if (ret == ASTAR_RET::SUCCESS)
      {
        a_star_pathes.push_back(a_star_->getPath());
      }
      else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
      {
        segment_ids[i].second = segment_ids[i + 1].second;
        segment_ids.erase(segment_ids.begin() + i + 1);
        --i;
        ROS_WARN("A corner case 2, I have never exeam it. (connected to next segment)");
      }
      else
      {
        bool recovered = false;
        if (enable_astar_recover_)
        {
          const int max_expand = std::max(0, astar_recover_max_expand_);
          for (int e = 1; e <= max_expand && !recovered; ++e)
          {
            int in_try = std::min(in_idx + e, static_cast<int>(init_points.cols()) - 1);
            int out_try = std::max(out_idx - e, 0);
            if (in_try <= out_try)
              continue;
            Eigen::Vector3d in2(init_points.col(in_try)), out2(init_points.col(out_try));
            findNearbyFreeAstarEndpoint(in2, out2, in2);
            findNearbyFreeAstarEndpoint(out2, in2, out2);
            ASTAR_RET ret2 = a_star_->AstarSearch(grid_map_->getResolution(), in2, out2);
            if (ret2 == ASTAR_RET::SUCCESS)
            {
              auto recovered_path = a_star_->getPath();
              if (astar_recover_los_downsample_)
              {
                auto pruned_path = losDownsample(recovered_path);
                if (pruned_path.size() >= 2)
                  recovered_path = pruned_path;
              }
              a_star_pathes.push_back(recovered_path);
              segment_ids[i].second = in_try;
              segment_ids[i].first = out_try;
              recovered = true;
              ROS_WARN("A* recover success. seg=%zu, expand=%d, los_downsample=%d", i, e, astar_recover_los_downsample_ ? 1 : 0);
            }
          }
        }
        if (recovered)
        {
          continue;
        }

        ROS_WARN_COND(VERBOSE_OUTPUT, "A-star error, force return!");
        ROS_WARN("finelyCheck A-star error (ret: %d), segment %zu/%zu, force return is canceled, we just skip this segment.", (int)ret, i, segment_ids.size());
        segment_ids.erase(segment_ids.begin() + i);
        --i;
        // We no longer return CHK_RET::ERR here to prevent frequent optimizer aborts!
      }
    }

    latest_a_star_paths_ = a_star_pathes;

    /*** calculate bounds ***/
    int id_low_bound, id_up_bound;
    vector<std::pair<int, int>> bounds(segment_ids.size());
    for (size_t i = 0; i < segment_ids.size(); i++)
    {

      if (i == 0) // first segment
      {
        id_low_bound = 1;
        if (segment_ids.size() > 1)
        {
          id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
        }
        else
        {
          id_up_bound = init_points.cols() - 2;
        }
      }
      else if (i == segment_ids.size() - 1) // last segment, i != 0 here
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = init_points.cols() - 2;
      }
      else
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
      }

      bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
    }

    /*** Adjust segment length ***/
    vector<std::pair<int, int>> adjusted_segment_ids(segment_ids.size());
    constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient force
    int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      /*** Adjust segment length ***/
      num_points = segment_ids[i].second - segment_ids[i].first + 1;
      if (num_points < minimum_points)
      {
        double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

        adjusted_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first
                                            ? segment_ids[i].first - add_points_each_side
                                            : bounds[i].first;

        adjusted_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second
                                             ? segment_ids[i].second + add_points_each_side
                                             : bounds[i].second;
      }
      else
      {
        adjusted_segment_ids[i].first = segment_ids[i].first;
        adjusted_segment_ids[i].second = segment_ids[i].second;
      }
    }

    for (size_t i = 1; i < adjusted_segment_ids.size(); i++) // Avoid overlap
    {
      if (adjusted_segment_ids[i - 1].second >= adjusted_segment_ids[i].first)
      {
        double middle = (double)(adjusted_segment_ids[i - 1].second + adjusted_segment_ids[i].first) / 2.0;
        adjusted_segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
        adjusted_segment_ids[i].first = static_cast<int>(middle + 1.1);
      }
    }

    // Used for return
    vector<std::pair<int, int>> final_segment_ids;

    /*** Assign data to each segment ***/
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      // step 1
      for (int j = adjusted_segment_ids[i].first; j <= adjusted_segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
      {
        Eigen::Vector3d ctrl_pts_law(init_points.col(j + 1) - init_points.col(j - 1)), intersection_point;
        int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law), init_val = val;
        while (true)
        {

          last_Astar_id = Astar_id;

          if (val >= 0)
          {
            ++Astar_id; // Previous Astar search from back to head
            if (Astar_id >= (int)a_star_pathes[i].size())
            {
              break;
            }
          }
          else
          {
            --Astar_id;
            if (Astar_id < 0)
            {
              break;
            }
          }

          val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law);

          if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
          {
            intersection_point =
                a_star_pathes[i][Astar_id] +
                ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(init_points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                );

            got_intersection_id = j;
            break;
          }
        }

        if (got_intersection_id >= 0)
        {
          double length = (intersection_point - init_points.col(j)).norm();
          if (length > 1e-5)
          {
            cps_.flag_temp[j] = true;
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
            {
              bool occ = grid_map_->getInflateOccupancy((a / length) * intersection_point + (1 - a / length) * init_points.col(j));

              if (occ || a < grid_map_->getResolution())
              {
                if (occ)
                  a += grid_map_->getResolution();
                cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * init_points.col(j));
                cps_.direction[j].push_back(normalizedPlanarDirection(intersection_point - init_points.col(j)));
                break;
              }
            }
          }
          else
          {
            got_intersection_id = -1;
          }
        }
      }

      /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
      if (segment_ids[i].second - segment_ids[i].first == 1)
      {
        Eigen::Vector3d ctrl_pts_law(init_points.col(segment_ids[i].second) - init_points.col(segment_ids[i].first)), intersection_point;
        Eigen::Vector3d middle_point = (init_points.col(segment_ids[i].second) + init_points.col(segment_ids[i].first)) / 2;
        int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law), init_val = val;
        while (true)
        {

          last_Astar_id = Astar_id;

          if (val >= 0)
          {
            ++Astar_id; // Previous Astar search from back to head
            if (Astar_id >= (int)a_star_pathes[i].size())
            {
              break;
            }
          }
          else
          {
            --Astar_id;
            if (Astar_id < 0)
            {
              break;
            }
          }

          val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law);

          if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
          {
            intersection_point =
                a_star_pathes[i][Astar_id] +
                ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(middle_point - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                );

            if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
            {
              cps_.flag_temp[segment_ids[i].first] = true;
              cps_.base_point[segment_ids[i].first].push_back(init_points.col(segment_ids[i].first));
              cps_.direction[segment_ids[i].first].push_back(normalizedPlanarDirection(intersection_point - middle_point));

              got_intersection_id = segment_ids[i].first;
            }
            break;
          }
        }
      }

      //step 3
      if (got_intersection_id >= 0)
      {
        for (int j = got_intersection_id + 1; j <= adjusted_segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        for (int j = got_intersection_id - 1; j >= adjusted_segment_ids[i].first; --j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }

        final_segment_ids.push_back(adjusted_segment_ids[i]);
      }
      else
      {
        // Just ignore, it does not matter ^_^.
        // ROS_ERROR("Failed to generate direction! segment_id=%d", i);
      }
    }

    segments = final_segment_ids;
    return CHK_RET::FINISH;
  }

  bool PolyTrajOptimizer::roughlyCheckConstraintPoints(void)
  {

    // int end_idx = cps_.cp_size - 1;

    /*** Check and segment the initial trajectory according to obstacles ***/
    int in_id, out_id;
    vector<std::pair<int, int>> segment_ids;
    bool flag_new_obs_valid = false;
    int i_end = ConstraintPoints::two_thirds_id(cps_.points, touch_goal_); // only check closed 2/3 points.
    for (int i = 1; i <= i_end; ++i)
    {

      bool occ = grid_map_->getInflateOccupancy(cps_.points.col(i));

      /*** check if the new collision will be valid ***/
      if (occ)
      {
        for (size_t k = 0; k < cps_.direction[i].size(); ++k)
        {
          if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * grid_map_->getResolution()) // current point is outside all the collision_points.
          {
            occ = false;
            break;
          }
        }
      }

      if (occ)
      {
        flag_new_obs_valid = true;

        int j;
        for (j = i - 1; j >= 0; --j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j));
          if (!occ)
          {
            in_id = j;
            break;
          }
        }
        if (j < 0) // fail to get the obs free point
        {
          ROS_ERROR("The drone is in obstacle. It means a crash in real-world.");
          in_id = 0;
        }

        for (j = i + 1; j < cps_.cp_size; ++j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j));

          if (!occ)
          {
            out_id = j;
            break;
          }
        }
        if (j >= cps_.cp_size) // fail to get the obs free point
        {
          ROS_WARN("Local target in collision, skip this planning.");

          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }

        i = j + 1;

        segment_ids.push_back(std::pair<int, int>(in_id, out_id));
      }
    }

    if (flag_new_obs_valid)
    {
      vector<vector<Eigen::Vector3d>> a_star_pathes;
      auto losVisible = [this](const Eigen::Vector3d &a, const Eigen::Vector3d &b) -> bool
      {
        Eigen::Vector3d d = b - a;
        const double dist = d.norm();
        if (dist < 1e-6)
          return true;
        const double step = std::max(1e-3, grid_map_->getResolution() * 0.5);
        const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
        d /= dist;
        for (int k = 0; k <= n; ++k)
        {
          Eigen::Vector3d p = a + d * (k * step);
          if (grid_map_->getInflateOccupancy(p) != 0)
            return false;
        }
        return true;
      };
      auto losDownsample = [&losVisible](const vector<Eigen::Vector3d> &path) -> vector<Eigen::Vector3d>
      {
        if (path.size() <= 2)
          return path;
        vector<Eigen::Vector3d> out;
        out.reserve(path.size());
        int curr = 0;
        out.push_back(path.front());
        while (curr < static_cast<int>(path.size()) - 1)
        {
          int vis = curr + 1;
          for (int i = static_cast<int>(path.size()) - 1; i > curr + 1; --i)
          {
            if (losVisible(path[curr], path[i]))
            {
              vis = i;
              break;
            }
          }
          out.push_back(path[vis]);
          curr = vis;
        }
        return out;
      };
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        int in_idx = segment_ids[i].second;
        int out_idx = segment_ids[i].first;

        while (in_idx < cps_.points.cols() - 1 && grid_map_->getInflateOccupancy(cps_.points.col(in_idx)) == 1) {
            in_idx++;
        }
        while (out_idx > 0 && grid_map_->getInflateOccupancy(cps_.points.col(out_idx)) == 1) {
            out_idx--;
        }
        segment_ids[i].second = in_idx;
        segment_ids[i].first = out_idx;

        /*** a star search ***/
        Eigen::Vector3d in(cps_.points.col(in_idx)), out(cps_.points.col(out_idx));
        findNearbyFreeAstarEndpoint(in, out, in);
        findNearbyFreeAstarEndpoint(out, in, out);
        ASTAR_RET ret = a_star_->AstarSearch(/*(in-out).norm()/10+0.05*/ grid_map_->getResolution(), in, out);
        if (ret == ASTAR_RET::SUCCESS)
        {
          a_star_pathes.push_back(a_star_->getPath());
        }
        else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
        {
          segment_ids[i].second = segment_ids[i + 1].second;
          segment_ids.erase(segment_ids.begin() + i + 1);
          --i;
          ROS_WARN("A corner case 2, I have never exeam it.");
        }
        else
        {
          bool recovered = false;
          if (enable_astar_recover_)
          {
            const int max_expand = std::max(0, astar_recover_max_expand_);
            for (int e = 1; e <= max_expand && !recovered; ++e)
            {
              int in_try = std::min(in_idx + e, static_cast<int>(cps_.points.cols()) - 1);
              int out_try = std::max(out_idx - e, 0);
              if (in_try <= out_try)
                continue;
              Eigen::Vector3d in2(cps_.points.col(in_try)), out2(cps_.points.col(out_try));
              findNearbyFreeAstarEndpoint(in2, out2, in2);
              findNearbyFreeAstarEndpoint(out2, in2, out2);
              ASTAR_RET ret2 = a_star_->AstarSearch(grid_map_->getResolution(), in2, out2);
              if (ret2 == ASTAR_RET::SUCCESS)
              {
                auto recovered_path = a_star_->getPath();
                if (astar_recover_los_downsample_)
                {
                  auto pruned_path = losDownsample(recovered_path);
                  if (pruned_path.size() >= 2)
                    recovered_path = pruned_path;
                }
                a_star_pathes.push_back(recovered_path);
                segment_ids[i].second = in_try;
                segment_ids[i].first = out_try;
                recovered = true;
                ROS_WARN("A* rebound recover success. seg=%zu, expand=%d, los_downsample=%d", i, e, astar_recover_los_downsample_ ? 1 : 0);
              }
            }
          }
          if (recovered)
          {
            continue;
          }

          ROS_ERROR_COND(VERBOSE_OUTPUT, "A-star error");
          segment_ids.erase(segment_ids.begin() + i);
          --i;
        }
      }

      latest_a_star_paths_ = a_star_pathes;

      for (size_t i = 1; i < segment_ids.size(); i++) // Avoid overlap
      {
        if (segment_ids[i - 1].second >= segment_ids[i].first)
        {
          double middle = (double)(segment_ids[i - 1].second + segment_ids[i].first) / 2.0;
          segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
          segment_ids[i].first = static_cast<int>(middle + 1.1);
        }
      }

      /*** Assign parameters to each segment ***/
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        // step 1
        for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
          cps_.flag_temp[j] = false;

        // step 2
        int got_intersection_id = -1;
        for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
        {
          Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)), intersection_point;
          int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
          double val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), init_val = val;
          while (true)
          {

            last_Astar_id = Astar_id;

            if (val >= 0)
            {
              ++Astar_id; // Previous Astar search from back to head
              if (Astar_id >= (int)a_star_pathes[i].size())
              {
                break;
              }
            }
            else
            {
              --Astar_id;
              if (Astar_id < 0)
              {
                break;
              }
            }

            val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

            if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
            {
              intersection_point =
                  a_star_pathes[i][Astar_id] +
                  ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                   (ctrl_pts_law.dot(cps_.points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                  );

              got_intersection_id = j;
              break;
            }
          }

          if (got_intersection_id >= 0)
          {
            double length = (intersection_point - cps_.points.col(j)).norm();
            if (length > 1e-5)
            {
              cps_.flag_temp[j] = true;
              for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
              {
                bool occ = grid_map_->getInflateOccupancy((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));

                if (occ || a < grid_map_->getResolution())
                {
                  if (occ)
                    a += grid_map_->getResolution();
                  cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
                  cps_.direction[j].push_back(normalizedPlanarDirection(intersection_point - cps_.points.col(j)));
                  break;
                }
              }
            }
            else
            {
              got_intersection_id = -1;
            }
          }
        }

        //step 3
        if (got_intersection_id >= 0)
        {
          for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
              cps_.direction[j].push_back(cps_.direction[j - 1].back());
            }

          for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
              cps_.direction[j].push_back(cps_.direction[j + 1].back());
            }
        }
        else
          ROS_WARN_COND(VERBOSE_OUTPUT, "Failed to generate direction. It doesn't matter.");
      }

      force_stop_type_ = STOP_FOR_REBOUND;
      return true;
    }

    latest_a_star_paths_.clear();

    return false;
  }

  bool PolyTrajOptimizer::allowRebound(void) //zxzxzx
  {
    // criterion 1
    if (iter_num_ < 3)
      return false;

    // criterion 2
    double min_product = 1;
    for (int i = 3; i <= cps_.points.cols() - 4; ++i) // ignore head and tail
    {
      double product = ((cps_.points.col(i) - cps_.points.col(i - 1)).normalized()).dot((cps_.points.col(i + 1) - cps_.points.col(i)).normalized());
      if (product < min_product)
      {
        min_product = product;
      }
    }
    if (min_product < 0.87) // 30 degree
      return false;

    // criterion 3
    if (multitopology_data_.use_multitopology_trajs)
    {
      if (!multitopology_data_.initial_obstacles_avoided)
      {
        bool avoided = true;
        for (int i = 1; i < cps_.points.cols() - 1; ++i)
        {
          if (cps_.base_point[i].size() > 0)
          {
            // Only adopts "0" since finelyCheckAndSetConstraintPoints() after one optimization can add more base_points.
            if ((cps_.points.col(i) - cps_.base_point[i][0]).dot(cps_.direction[i][0]) < 0)
            {
              avoided = false;
              break;
            }
          }
        }

        multitopology_data_.initial_obstacles_avoided = avoided;
      }

      if (!multitopology_data_.initial_obstacles_avoided)
      {
        return false;
      }
    }

    // all the criterion passed
    return true;
  }

  /* multi-topo support */
  std::vector<ConstraintPoints> PolyTrajOptimizer::distinctiveTrajs(vector<std::pair<int, int>> segments)
  {
    if (segments.size() == 0) // will be invoked again later.
    {
      std::vector<ConstraintPoints> oneSeg;
      oneSeg.push_back(cps_);
      return oneSeg;
    }

    constexpr int MAX_TRAJS = 8;
    constexpr int VARIS = 2;
    int seg_upbound = std::min((int)segments.size(), static_cast<int>(floor(log(MAX_TRAJS) / log(VARIS))));
    std::vector<ConstraintPoints> control_pts_buf;
    control_pts_buf.reserve(MAX_TRAJS);
    const double RESOLUTION = grid_map_->getResolution();
    const double CTRL_PT_DIST = (cps_.points.col(0) - cps_.points.col(cps_.cp_size - 1)).norm() / (cps_.cp_size - 1);

    // Step 1. Find the opposite vectors and base points for every segment.
    std::vector<std::pair<ConstraintPoints, ConstraintPoints>> RichInfoSegs;
    for (int i = 0; i < seg_upbound; i++)
    {
      std::pair<ConstraintPoints, ConstraintPoints> RichInfoOneSeg;
      ConstraintPoints RichInfoOneSeg_temp;
      cps_.segment(RichInfoOneSeg_temp, segments[i].first, segments[i].second);
      RichInfoOneSeg.first = RichInfoOneSeg_temp;
      RichInfoOneSeg.second = RichInfoOneSeg_temp;
      RichInfoSegs.push_back(RichInfoOneSeg);
    }

    for (int i = 0; i < seg_upbound; i++)
    {

      // 1.1 Find the start occupied point id and the last occupied point id
      if (RichInfoSegs[i].first.cp_size > 1)
      {
        int occ_start_id = -1, occ_end_id = -1;
        Eigen::Vector3d occ_start_pt, occ_end_pt;
        for (int j = 0; j < RichInfoSegs[i].first.cp_size - 1; j++)
        {
          double step_size = RESOLUTION / (RichInfoSegs[i].first.points.col(j) - RichInfoSegs[i].first.points.col(j + 1)).norm() / 2;
          for (double a = 1; a > 0; a -= step_size)
          {
            Eigen::Vector3d pt(a * RichInfoSegs[i].first.points.col(j) + (1 - a) * RichInfoSegs[i].first.points.col(j + 1));
            if (grid_map_->getInflateOccupancy(pt))
            {
              occ_start_id = j;
              occ_start_pt = pt;
              goto exit_multi_loop1;
            }
          }
        }
      exit_multi_loop1:;
        for (int j = RichInfoSegs[i].first.cp_size - 1; j >= 1; j--)
        {
          ;
          double step_size = RESOLUTION / (RichInfoSegs[i].first.points.col(j) - RichInfoSegs[i].first.points.col(j - 1)).norm();
          for (double a = 1; a > 0; a -= step_size)
          {
            Eigen::Vector3d pt(a * RichInfoSegs[i].first.points.col(j) + (1 - a) * RichInfoSegs[i].first.points.col(j - 1));
            if (grid_map_->getInflateOccupancy(pt))
            {
              occ_end_id = j;
              occ_end_pt = pt;
              goto exit_multi_loop2;
            }
          }
        }
      exit_multi_loop2:;

        // double check
        if (occ_start_id == -1 || occ_end_id == -1)
        {
          // It means that the first or the last control points of one segment are in obstacles, which is not allowed.
          // ROS_WARN("What? occ_start_id=%d, occ_end_id=%d", occ_start_id, occ_end_id);

          segments.erase(segments.begin() + i);
          RichInfoSegs.erase(RichInfoSegs.begin() + i);
          seg_upbound--;
          i--;

          continue;
        }

        // 1.2 Reverse the vector and find new base points from occ_start_id to occ_end_id.
        for (int j = occ_start_id; j <= occ_end_id; j++)
        {
          Eigen::Vector3d base_pt_reverse, base_vec_reverse;
          if (RichInfoSegs[i].first.base_point[j].size() != 1)
          {
            cout << "RichInfoSegs[" << i << "].first.base_point[" << j << "].size()=" << RichInfoSegs[i].first.base_point[j].size() << endl;
            ROS_ERROR("Wrong number of base_points!!! Should not be happen!.");

            cout << setprecision(5);
            cout << "cps_" << endl;
            cout << " clearance=" << obs_clearance_ << " cps.size=" << cps_.cp_size << endl;
            for (int temp_i = 0; temp_i < cps_.cp_size; temp_i++)
            {
              if (cps_.base_point[temp_i].size() > 1 && cps_.base_point[temp_i].size() < 1000)
              {
                ROS_ERROR("Should not happen!!!");
                cout << "######" << cps_.points.col(temp_i).transpose() << endl;
                for (size_t temp_j = 0; temp_j < cps_.base_point[temp_i].size(); temp_j++)
                  cout << "      " << cps_.base_point[temp_i][temp_j].transpose() << " @ " << cps_.direction[temp_i][temp_j].transpose() << endl;
              }
            }

            std::vector<ConstraintPoints> blank;
            return blank;
          }

          base_vec_reverse = -RichInfoSegs[i].first.direction[j][0];

          // The start and the end case must get taken special care of.
          if (j == occ_start_id)
          {
            base_pt_reverse = occ_start_pt;
          }
          else if (j == occ_end_id)
          {
            base_pt_reverse = occ_end_pt;
          }
          else
          {
            base_pt_reverse = RichInfoSegs[i].first.points.col(j) + base_vec_reverse * (RichInfoSegs[i].first.base_point[j][0] - RichInfoSegs[i].first.points.col(j)).norm();
          }

          if (grid_map_->getInflateOccupancy(base_pt_reverse)) // Search outward.
          {
            double l_upbound = 5 * CTRL_PT_DIST; // "5" is the threshold.
            double l = RESOLUTION;
            for (; l <= l_upbound; l += RESOLUTION)
            {
              Eigen::Vector3d base_pt_temp = base_pt_reverse + l * base_vec_reverse;
              if (!grid_map_->getInflateOccupancy(base_pt_temp))
              {
                RichInfoSegs[i].second.base_point[j][0] = base_pt_temp;
                RichInfoSegs[i].second.direction[j][0] = base_vec_reverse;
                break;
              }
            }
            if (l > l_upbound)
            {
              ROS_WARN_COND(VERBOSE_OUTPUT, "Can't find the new base points at the opposite within the threshold. i=%d, j=%d", i, j);

              segments.erase(segments.begin() + i);
              RichInfoSegs.erase(RichInfoSegs.begin() + i);
              seg_upbound--;
              i--;

              goto exit_multi_loop3; // break "for (int j = 0; j < RichInfoSegs[i].first.size; j++)"
            }
          }
          else if ((base_pt_reverse - RichInfoSegs[i].first.points.col(j)).norm() >= RESOLUTION) // Unnecessary to search.
          {
            RichInfoSegs[i].second.base_point[j][0] = base_pt_reverse;
            RichInfoSegs[i].second.direction[j][0] = base_vec_reverse;
          }
          else
          {
            ROS_WARN_COND(VERBOSE_OUTPUT, "base_point and control point are too close!");
            if (VERBOSE_OUTPUT)
              cout << "base_point=" << RichInfoSegs[i].first.base_point[j][0].transpose() << " control point=" << RichInfoSegs[i].first.points.col(j).transpose() << endl;

            segments.erase(segments.begin() + i);
            RichInfoSegs.erase(RichInfoSegs.begin() + i);
            seg_upbound--;
            i--;

            goto exit_multi_loop3; // break "for (int j = 0; j < RichInfoSegs[i].first.size; j++)"
          }
        }

        // 1.3 Assign the base points to control points within [0, occ_start_id) and (occ_end_id, RichInfoSegs[i].first.size()-1].
        if (RichInfoSegs[i].second.cp_size)
        {
          for (int j = occ_start_id - 1; j >= 0; j--)
          {
            RichInfoSegs[i].second.base_point[j][0] = RichInfoSegs[i].second.base_point[occ_start_id][0];
            RichInfoSegs[i].second.direction[j][0] = RichInfoSegs[i].second.direction[occ_start_id][0];
          }
          for (int j = occ_end_id + 1; j < RichInfoSegs[i].second.cp_size; j++)
          {
            RichInfoSegs[i].second.base_point[j][0] = RichInfoSegs[i].second.base_point[occ_end_id][0];
            RichInfoSegs[i].second.direction[j][0] = RichInfoSegs[i].second.direction[occ_end_id][0];
          }
        }

      exit_multi_loop3:;
      }
      else
      {
        Eigen::Vector3d base_vec_reverse = -RichInfoSegs[i].first.direction[0][0];
        Eigen::Vector3d base_pt_reverse = RichInfoSegs[i].first.points.col(0) + base_vec_reverse * (RichInfoSegs[i].first.base_point[0][0] - RichInfoSegs[i].first.points.col(0)).norm();

        if (grid_map_->getInflateOccupancy(base_pt_reverse)) // Search outward.
        {
          double l_upbound = 5 * CTRL_PT_DIST; // "5" is the threshold.
          double l = RESOLUTION;
          for (; l <= l_upbound; l += RESOLUTION)
          {
            Eigen::Vector3d base_pt_temp = base_pt_reverse + l * base_vec_reverse;
            if (!grid_map_->getInflateOccupancy(base_pt_temp))
            {
              RichInfoSegs[i].second.base_point[0][0] = base_pt_temp;
              RichInfoSegs[i].second.direction[0][0] = base_vec_reverse;
              break;
            }
          }
          if (l > l_upbound)
          {
            ROS_WARN_COND(VERBOSE_OUTPUT, "Can't find the new base points at the opposite within the threshold, 2. i=%d", i);

            segments.erase(segments.begin() + i);
            RichInfoSegs.erase(RichInfoSegs.begin() + i);
            seg_upbound--;
            i--;
          }
        }
        else if ((base_pt_reverse - RichInfoSegs[i].first.points.col(0)).norm() >= RESOLUTION) // Unnecessary to search.
        {
          RichInfoSegs[i].second.base_point[0][0] = base_pt_reverse;
          RichInfoSegs[i].second.direction[0][0] = base_vec_reverse;
        }
        else
        {
          ROS_WARN_COND(VERBOSE_OUTPUT, "base_point and control point are too close!, 2");
          if (VERBOSE_OUTPUT)
            cout << "base_point=" << RichInfoSegs[i].first.base_point[0][0].transpose() << " control point=" << RichInfoSegs[i].first.points.col(0).transpose() << endl;

          segments.erase(segments.begin() + i);
          RichInfoSegs.erase(RichInfoSegs.begin() + i);
          seg_upbound--;
          i--;
        }
      }
    }

    // Step 2. Assemble each segment to make up the new control point sequence.
    if (seg_upbound == 0) // After the erase operation above, segment legth will decrease to 0 again.
    {
      std::vector<ConstraintPoints> oneSeg;
      oneSeg.push_back(cps_);
      return oneSeg;
    }

    std::vector<int> selection(seg_upbound);
    std::fill(selection.begin(), selection.end(), 0);
    selection[0] = -1; // init
    int max_traj_nums = static_cast<int>(pow(VARIS, seg_upbound));
    for (int i = 0; i < max_traj_nums; i++)
    {
      // 2.1 Calculate the selection table.
      int digit_id = 0;
      selection[digit_id]++;
      while (digit_id < seg_upbound && selection[digit_id] >= VARIS)
      {
        selection[digit_id] = 0;
        digit_id++;
        if (digit_id >= seg_upbound)
        {
          ROS_ERROR("Should not happen!!! digit_id=%d, seg_upbound=%d", digit_id, seg_upbound);
        }
        selection[digit_id]++;
      }

      // 2.2 Assign params according to the selection table.
      ConstraintPoints cpsOneSample;
      cpsOneSample.resize_cp(cps_.cp_size);
      int cp_id = 0, seg_id = 0, cp_of_seg_id = 0;
      while (/*seg_id < RichInfoSegs.size() ||*/ cp_id < cps_.cp_size)
      {

        if (seg_id >= seg_upbound || cp_id < segments[seg_id].first || cp_id > segments[seg_id].second)
        {
          cpsOneSample.points.col(cp_id) = cps_.points.col(cp_id);
          cpsOneSample.base_point[cp_id] = cps_.base_point[cp_id];
          cpsOneSample.direction[cp_id] = cps_.direction[cp_id];
        }
        else if (cp_id >= segments[seg_id].first && cp_id <= segments[seg_id].second)
        {
          if (!selection[seg_id]) // zx-todo
          {
            cpsOneSample.points.col(cp_id) = RichInfoSegs[seg_id].first.points.col(cp_of_seg_id);
            cpsOneSample.base_point[cp_id] = RichInfoSegs[seg_id].first.base_point[cp_of_seg_id];
            cpsOneSample.direction[cp_id] = RichInfoSegs[seg_id].first.direction[cp_of_seg_id];
            cp_of_seg_id++;
          }
          else
          {
            if (RichInfoSegs[seg_id].second.cp_size)
            {
              cpsOneSample.points.col(cp_id) = RichInfoSegs[seg_id].second.points.col(cp_of_seg_id);
              cpsOneSample.base_point[cp_id] = RichInfoSegs[seg_id].second.base_point[cp_of_seg_id];
              cpsOneSample.direction[cp_id] = RichInfoSegs[seg_id].second.direction[cp_of_seg_id];
              cp_of_seg_id++;
            }
            else
            {
              // Abandon this trajectory.
              goto abandon_this_trajectory;
            }
          }

          if (cp_id == segments[seg_id].second)
          {
            cp_of_seg_id = 0;
            seg_id++;
          }
        }
        else
        {
          ROS_ERROR("Shold not happen!!!!, cp_id=%d, seg_id=%d, segments.front().first=%d, segments.back().second=%d, segments[seg_id].first=%d, segments[seg_id].second=%d",
                    cp_id, seg_id, segments.front().first, segments.back().second, segments[seg_id].first, segments[seg_id].second);
        }

        cp_id++;
      }

      control_pts_buf.push_back(cpsOneSample);

    abandon_this_trajectory:;
    }

    return control_pts_buf;
  }

  /* callbacks by the L-BFGS optimizer */
  double PolyTrajOptimizer::costFunctionCallback(void *func_data, const double *x, double *grad, const int n)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);

    fill(opt->min_ellip_dist2_.begin(), opt->min_ellip_dist2_.end(), std::numeric_limits<double>::max());

    Eigen::Map<const Eigen::MatrixXd> P(x, 3, opt->piece_num_ - 1);
    // Eigen::VectorXd T(Eigen::VectorXd::Constant(piece_nums, opt->t2T(x[n - 1]))); // same t
    Eigen::Map<const Eigen::VectorXd> t(x + (3 * (opt->piece_num_ - 1)), opt->piece_num_);
    Eigen::Map<Eigen::MatrixXd> gradP(grad, 3, opt->piece_num_ - 1);
    Eigen::Map<Eigen::VectorXd> gradt(grad + (3 * (opt->piece_num_ - 1)), opt->piece_num_);
    Eigen::VectorXd T(opt->piece_num_);

    Eigen::VectorXd gradT(opt->piece_num_);
    double smoo_cost = 0, time_cost = 0;
    Eigen::VectorXd obs_swarm_feas_qvar_costs(5);

    opt->VirtualT2RealT(t, T); // Unbounded virtual time to real time

    opt->jerkOpt_.generate(P, T); // Generate trajectory from {P,T}

    opt->initAndGetSmoothnessGradCost2PT(gradT, smoo_cost); // Smoothness cost

    opt->addPVAJGradCost2CT(gradT, obs_swarm_feas_qvar_costs, opt->cps_num_prePiece_); // Time int cost

    if (opt->allowRebound())
    {
      opt->roughlyCheckConstraintPoints(); // Trajectory rebound
    }

    // Lock Z dimension for UGV: no optimization update is allowed on z.
    opt->jerkOpt_.get_gdC().col(2).setZero();
    opt->jerkOpt_.getGrad2TP(gradT, gradP); // Gradient prepagation
    gradP.row(2).setZero();

    opt->VirtualTGradCost(T, t, gradT, gradt, time_cost); // Real time back to virtual time

    opt->iter_num_ += 1;
    return smoo_cost + obs_swarm_feas_qvar_costs.sum() + time_cost;
  }

  int PolyTrajOptimizer::earlyExitCallback(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls)
  {
    PolyTrajOptimizer *opt = reinterpret_cast<PolyTrajOptimizer *>(func_data);

    return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
  }

  /* mappings between real world time and unconstrained virtual time */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT)
  {
    for (int i = 0; i < RT.size(); ++i)
    {
      VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                          : (1.0 - sqrt(2.0 / RT(i) - 1.0));
    }
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                          : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
    }
  }

  template <typename EIGENVEC, typename EIGENVECGD>
  void PolyTrajOptimizer::VirtualTGradCost(
      const Eigen::VectorXd &RT, const EIGENVEC &VT,
      const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
      double &costT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      double gdVT2Rt;
      if (VT(i) > 0)
      {
        gdVT2Rt = VT(i) + 1.0;
      }
      else
      {
        double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
        gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
      }

      gdVT(i) = (gdRT(i) + wei_time_) * gdVT2Rt;
    }

    costT = RT.sum() * wei_time_;
  }

  /* gradient and cost evaluation functions */
  template <typename EIGENVEC>
  void PolyTrajOptimizer::initAndGetSmoothnessGradCost2PT(EIGENVEC &gdT, double &cost)
  {
    jerkOpt_.initGradCost(gdT, cost);
  }

  template <typename EIGENVEC>
  void PolyTrajOptimizer::addPVAJGradCost2CT(EIGENVEC &gdT, Eigen::VectorXd &costs, const int &K)
  {
    //
    int N = gdT.size();
    Eigen::Vector3d pos, vel, acc, jer, sna;
    Eigen::Vector3d gradp, gradv, grada, gradj, gradv_yaw, grada_yaw;
    double costp, costv, costa, costj, costyaw;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
    double s1, s2, s3, s4, s5;
    double step, alpha;
    Eigen::Matrix<double, 6, 3> gradViolaPc, gradViolaVc, gradViolaAc, gradViolaJc;
    double gradViolaPt, gradViolaVt, gradViolaAt, gradViolaJt;
    double omg;
    int i_dp = 0;
    costs.setZero();
    // Eigen::MatrixXd constraint_pts(3, N * K + 1);

    // printf("A\n");

    // int innerLoop;
    double t = 0;
    for (int i = 0; i < N; ++i)
    {

      const Eigen::Matrix<double, 6, 3> &c = jerkOpt_.get_b().block<6, 3>(i * 6, 0);
      step = jerkOpt_.get_T1()(i) / K;
      s1 = 0.0;
      // innerLoop = K;

      for (int j = 0; j <= K; ++j)
      {
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
        beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
        beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120.0 * s1;
        alpha = 1.0 / K * j;
        pos = c.transpose() * beta0;
        vel = c.transpose() * beta1;
        acc = c.transpose() * beta2;
        jer = c.transpose() * beta3;
        sna = c.transpose() * beta4;

        omg = (j == 0 || j == K) ? 0.5 : 1.0;

        cps_.points.col(i_dp) = pos;

        // collision
        if (obstacleGradCostP(i_dp, pos, gradp, costp))
        {
          gradp(2) = 0.0;
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradp.transpose() * vel;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaPc;
          gdT(i) += omg * (costp / K + step * gradViolaPt);
          costs(0) += omg * step * costp;
        }

        // swarm
        double gradt, grad_prev_t;
        if (swarmGradCostP(i_dp, t + step * j, pos, vel, gradp, gradt, grad_prev_t, costp))
        {
          gradp(2) = 0.0;
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradt;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaPc;
          gdT(i) += omg * (costp / K + step * gradViolaPt);
          if (i > 0)
          {
            gdT.head(i).array() += omg * step * grad_prev_t;
          }
          costs(1) += omg * step * costp;
        }

        // feasibility
        if (feasibilityGradCostV(vel, pos, gradv, costv))
        {
          gradv(2) = 0.0;
          gradViolaVc = beta1 * gradv.transpose();
          gradViolaVt = alpha * gradv.transpose() * acc;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaVc;
          gdT(i) += omg * (costv / K + step * gradViolaVt);
          costs(2) += omg * step * costv;
        }

        if (feasibilityGradCostA(acc, grada, costa))
        {
          grada(2) = 0.0;
          gradViolaAc = beta2 * grada.transpose();
          gradViolaAt = alpha * grada.transpose() * jer;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaAc;
          gdT(i) += omg * (costa / K + step * gradViolaAt);
          costs(2) += omg * step * costa;
        }

        if (feasibilityGradCostJ(jer, gradj, costj))
        {
          gradj(2) = 0.0;
          gradViolaJc = beta3 * gradj.transpose();
          gradViolaJt = alpha * gradj.transpose() * sna;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaJc;
          gdT(i) += omg * (costj / K + step * gradViolaJt);
          costs(2) += omg * step * costj;
        }

        if (feasibilityGradCostYawRate(vel, acc, gradv_yaw, grada_yaw, costyaw))
        {
          gradv_yaw(2) = 0.0;
          grada_yaw(2) = 0.0;
          gradViolaVc = beta1 * gradv_yaw.transpose();
          gradViolaAc = beta2 * grada_yaw.transpose();
          gradViolaVt = alpha * gradv_yaw.transpose() * acc;
          gradViolaAt = alpha * grada_yaw.transpose() * jer;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * (gradViolaVc + gradViolaAc);
          gdT(i) += omg * (costyaw / K + step * (gradViolaVt + gradViolaAt));
          costs(4) += omg * step * costyaw;
        }

        // printf("L\n");

        s1 += step;
        if (j != K || (j == K && i == N - 1))
        {
          ++i_dp;
        }
      }

      t += jerkOpt_.get_T1()(i);
    }

    // quratic variance
    Eigen::MatrixXd gdp;
    double var;
    // lengthVarianceWithGradCost2p(cps_.points, K, gdp, var);
    distanceSqrVarianceWithGradCost2p(cps_.points, gdp, var);
    gdp.row(2).setZero();

    i_dp = 0;
    for (int i = 0; i < N; ++i)
    {
      step = jerkOpt_.get_T1()(i) / K;
      s1 = 0.0;

      for (int j = 0; j <= K; ++j)
      {
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        alpha = 1.0 / K * j;
        vel = jerkOpt_.get_b().block<6, 3>(i * 6, 0).transpose() * beta1;

        omg = (j == 0 || j == K) ? 0.5 : 1.0;

        gradViolaPc = beta0 * gdp.col(i_dp).transpose();
        gradViolaPt = alpha * gdp.col(i_dp).transpose() * vel;
        jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * gradViolaPc;
        gdT(i) += omg * (gradViolaPt);

        s1 += step;
        if (j != K || (j == K && i == N - 1))
        {
          ++i_dp;
        }
      }
    }

    costs(3) += var;
  }

  bool PolyTrajOptimizer::obstacleGradCostP(const int i_dp,
                                            const Eigen::Vector3d &p,
                                            Eigen::Vector3d &gradp,
                                            double &costp)
  {
    if (i_dp == 0 || i_dp > ConstraintPoints::two_thirds_id(cps_.points, touch_goal_)) // only apply to first 2/3
      return false;

    bool ret = false;

    gradp.setZero();
    costp = 0;

    // Obatacle cost
    for (size_t j = 0; j < cps_.direction[i_dp].size(); ++j)
    {
      Eigen::Vector3d ray = (p - cps_.base_point[i_dp][j]);
      double dist = ray.dot(cps_.direction[i_dp][j]);
      double dist_err = obs_clearance_ - dist;
      double dist_err_soft = obs_clearance_soft_ - dist;
      Eigen::Vector3d dist_grad = cps_.direction[i_dp][j];

      if (dist_err > 0)
      {
        ret = true;
        penalty_diag_stats_.obs_hit++;
        penalty_diag_stats_.obs_max_raw = std::max(penalty_diag_stats_.obs_max_raw, dist_err);
        const double de = enable_penalty_clamp_ ? std::min(dist_err, std::max(1e-3, obs_violation_cap_)) : dist_err;
        if (enable_penalty_clamp_ && dist_err > de + 1e-12)
        {
          penalty_diag_stats_.obs_clamp++;
        }
        costp += wei_obs_ * pow(de, 3);
        gradp += -wei_obs_ * 3.0 * de * de * dist_grad;
      }

      if (dist_err_soft > 0)
      {
        ret = true;
        penalty_diag_stats_.obs_soft_hit++;
        penalty_diag_stats_.obs_soft_max_raw = std::max(penalty_diag_stats_.obs_soft_max_raw, dist_err_soft);
        const double de_soft = enable_penalty_clamp_ ? std::min(dist_err_soft, std::max(1e-3, obs_soft_violation_cap_)) : dist_err_soft;
        if (enable_penalty_clamp_ && dist_err_soft > de_soft + 1e-12)
        {
          penalty_diag_stats_.obs_soft_clamp++;
        }
        double r = 0.05;
        double rsqr = r * r;
        double term = sqrt(1.0 + de_soft * de_soft / rsqr);
        costp += wei_obs_soft_ * rsqr * (term - 1.0);
        gradp += -wei_obs_soft_ * de_soft / term * dist_grad;
      }
    }

    gradp(2) = 0.0;

    return ret;
  }

  bool PolyTrajOptimizer::swarmGradCostP(const int i_dp,
                                         const double t,
                                         const Eigen::Vector3d &p,
                                         const Eigen::Vector3d &v,
                                         Eigen::Vector3d &gradp,
                                         double &gradt,
                                         double &grad_prev_t,
                                         double &costp)
  {
    if (i_dp <= 0 || i_dp > ConstraintPoints::two_thirds_id(cps_.points, touch_goal_)) // only apply to first 2/3
      return false;

    bool ret = false;

    gradp.setZero();
    gradt = 0;
    grad_prev_t = 0;
    costp = 0;

    constexpr double a = 2.0, b = 1.0, inv_a2 = 1 / a / a, inv_b2 = 1 / b / b;

    for (size_t id = 0; id < swarm_trajs_->size(); id++)
    {
      if ((swarm_trajs_->at(id).drone_id < 0) || swarm_trajs_->at(id).drone_id == drone_id_)
      {
        continue;
      }

      double traj_i_satrt_time = swarm_trajs_->at(id).start_time;
      double pt_time = (t_now_ - traj_i_satrt_time) + t; // never assign a high-precision golbal time to a double directly!
      const double CLEARANCE = (swarm_clearance_ + swarm_trajs_->at(id).des_clearance) * 1.5; // 1.5 is to compensate slight constraint violation
      const double CLEARANCE2 = CLEARANCE * CLEARANCE;

      Eigen::Vector3d swarm_p, swarm_v;
      if (pt_time < swarm_trajs_->at(id).duration)
      {
        swarm_p = swarm_trajs_->at(id).traj.getPos(pt_time);
        swarm_v = swarm_trajs_->at(id).traj.getVel(pt_time);
      }
      else
      {
        double exceed_time = pt_time - swarm_trajs_->at(id).duration;
        swarm_v = swarm_trajs_->at(id).traj.getVel(swarm_trajs_->at(id).duration);
        swarm_p = swarm_trajs_->at(id).traj.getPos(swarm_trajs_->at(id).duration) +
                  exceed_time * swarm_v;
      }
      Eigen::Vector3d dist_vec = p - swarm_p;
      dist_vec(2) = 0.0;
      double ellip_dist2 = dist_vec(2) * dist_vec(2) * inv_a2 + (dist_vec(0) * dist_vec(0) + dist_vec(1) * dist_vec(1)) * inv_b2;
      double dist2_err = CLEARANCE2 - ellip_dist2;
      if (dist2_err > 0.0)
      {
        penalty_diag_stats_.swarm_hit++;
        penalty_diag_stats_.swarm_max_raw = std::max(penalty_diag_stats_.swarm_max_raw, dist2_err);
      }
      if (enable_penalty_clamp_ && dist2_err > 0.0)
      {
        const double dist2_err_old = dist2_err;
        dist2_err = std::min(dist2_err_old, std::max(1e-3, swarm_violation_cap_));
        if (dist2_err_old > dist2_err + 1e-12)
        {
          penalty_diag_stats_.swarm_clamp++;
        }
      }
      double dist2_err2 = dist2_err * dist2_err;
      double dist2_err3 = dist2_err2 * dist2_err;

      if (dist2_err3 > 0)
      {
        ret = true;

        costp += wei_swarm_mod_ * dist2_err3;

        Eigen::Vector3d dJ_dP = wei_swarm_mod_ * 3 * dist2_err2 * (-2) * Eigen::Vector3d(inv_b2 * dist_vec(0), inv_b2 * dist_vec(1), inv_a2 * dist_vec(2));
        dJ_dP(2) = 0.0;
        gradp += dJ_dP;
        gradt += dJ_dP.dot(v - swarm_v);
        grad_prev_t += dJ_dP.dot(-swarm_v);
      }

      if (min_ellip_dist2_[id] > ellip_dist2)
      {
        min_ellip_dist2_[id] = ellip_dist2;
      }
    }

    gradp(2) = 0.0;

    return ret;
  }

  double PolyTrajOptimizer::queryTerrainHeight(double x, double y) const
  {
    double z = grid_map_->getElevation(x, y);
    if (z == UNKNOWN_HEIGHT)
    {
      z = grid_map_->getNearestKnownElevation(x, y, std::max(terrain_vel_boost_lookahead_, 0.4));
    }
    return z;
  }

  double PolyTrajOptimizer::terrainVelocityLimitAtPosition(const Eigen::Vector3d &p,
                                                           const Eigen::Vector3d &v) const
  {
    if (!enable_terrain_vel_boost_)
    {
      return max_vel_;
    }

    Eigen::Vector3d planar_v = v;
    planar_v(2) = 0.0;
    const double speed_planar = planar_v.norm();
    if (speed_planar < 1e-3)
    {
      return max_vel_;
    }

    const double z0 = queryTerrainHeight(p.x(), p.y());
    if (z0 == UNKNOWN_HEIGHT)
    {
      return max_vel_;
    }

    const Eigen::Vector2d dir = planar_v.head<2>() / speed_planar;
    const Eigen::Vector2d ahead_xy = p.head<2>() + terrain_vel_boost_lookahead_ * dir;
    const double z1 = queryTerrainHeight(ahead_xy.x(), ahead_xy.y());
    if (z1 == UNKNOWN_HEIGHT)
    {
      return max_vel_;
    }

    const double uphill_grade =
        std::max(0.0, (z1 - z0) / std::max(terrain_vel_boost_lookahead_, 1e-3));
    if (uphill_grade <= 1e-3)
    {
      return max_vel_;
    }

    const double grade_used = std::min(uphill_grade, std::max(1e-3, terrain_vel_boost_grade_cap_));
    const double scale = 1.0 + terrain_vel_boost_gain_ * grade_used;
    return max_vel_ * std::clamp(scale, 1.0, std::max(1.0, terrain_vel_boost_max_scale_));
  }

  bool PolyTrajOptimizer::feasibilityGradCostV(const Eigen::Vector3d &v,
                                               const Eigen::Vector3d &p,
                                               Eigen::Vector3d &gradv,
                                               double &costv)
  {
    const double max_vel_local = terrainVelocityLimitAtPosition(p, v);
    double vpen = v.squaredNorm() - max_vel_local * max_vel_local;
    if (vpen > 0)
    {
      penalty_diag_stats_.dyn_hit++;
      penalty_diag_stats_.dyn_max_raw = std::max(penalty_diag_stats_.dyn_max_raw, vpen);
      if (enable_penalty_clamp_)
      {
        const double vpen_old = vpen;
        vpen = std::min(vpen_old, std::max(1e-3, dynamic_violation_cap_));
        if (vpen_old > vpen + 1e-12)
        {
          penalty_diag_stats_.dyn_clamp++;
        }
      }
      gradv = wei_feas_ * 6 * vpen * vpen * v;
      costv = wei_feas_ * vpen * vpen * vpen;
      return true;
    }
    return false;
  }

  bool PolyTrajOptimizer::feasibilityGradCostA(const Eigen::Vector3d &a,
                                               Eigen::Vector3d &grada,
                                               double &costa)
  {
    double apen = a.squaredNorm() - max_acc_ * max_acc_;
    if (apen > 0)
    {
      penalty_diag_stats_.dyn_hit++;
      penalty_diag_stats_.dyn_max_raw = std::max(penalty_diag_stats_.dyn_max_raw, apen);
      if (enable_penalty_clamp_)
      {
        const double apen_old = apen;
        apen = std::min(apen_old, std::max(1e-3, dynamic_violation_cap_));
        if (apen_old > apen + 1e-12)
        {
          penalty_diag_stats_.dyn_clamp++;
        }
      }
      grada = wei_feas_ * 6 * apen * apen * a;
      costa = wei_feas_ * apen * apen * apen;
      return true;
    }
    return false;
  }

  bool PolyTrajOptimizer::feasibilityGradCostJ(const Eigen::Vector3d &j,
                                               Eigen::Vector3d &gradj,
                                               double &costj)
  {
    double jpen = j.squaredNorm() - max_jer_ * max_jer_;
    if (jpen > 0)
    {
      penalty_diag_stats_.dyn_hit++;
      penalty_diag_stats_.dyn_max_raw = std::max(penalty_diag_stats_.dyn_max_raw, jpen);
      if (enable_penalty_clamp_)
      {
        const double jpen_old = jpen;
        jpen = std::min(jpen_old, std::max(1e-3, dynamic_violation_cap_));
        if (jpen_old > jpen + 1e-12)
        {
          penalty_diag_stats_.dyn_clamp++;
        }
      }
      gradj = wei_feas_ * 6 * jpen * jpen * j;
      costj = wei_feas_ * jpen * jpen * jpen;
      return true;
    }
    return false;
  }

  bool PolyTrajOptimizer::feasibilityGradCostYawRate(const Eigen::Vector3d &v,
                                                     const Eigen::Vector3d &a,
                                                     Eigen::Vector3d &gradv,
                                                     Eigen::Vector3d &grada,
                                                     double &costyaw)
  {
    // omega = (vx * ay - vy * ax) / (vx^2 + vy^2)
    // Penalize only when |omega| exceeds max_yaw_rate_.
    const double vx = v(0), vy = v(1);
    const double ax = a(0), ay = a(1);
    const double v2 = vx * vx + vy * vy;

    gradv.setZero();
    grada.setZero();
    costyaw = 0.0;

    if (wei_yaw_rate_ <= 1e-9 || max_yaw_rate_ <= 1e-9)
    {
      return false;
    }

    // Near zero speed: yaw-rate concept becomes ill-conditioned, skip penalty.
    if (v2 < 0.04)
    {
      return false;
    }

    const double q = v2 + std::max(1e-6, yaw_rate_eps_);
    const double cross = vx * ay - vy * ax;
    const double omega = cross / q;
    const double pen = omega * omega - max_yaw_rate_ * max_yaw_rate_;

    if (pen <= 0.0)
    {
      return false;
    }

    penalty_diag_stats_.yaw_hit++;
    penalty_diag_stats_.yaw_max_raw = std::max(penalty_diag_stats_.yaw_max_raw, pen);
    const double pen_used = enable_penalty_clamp_ ? std::min(pen, std::max(1e-3, yaw_rate_violation_cap_)) : pen;
    if (enable_penalty_clamp_ && pen > pen_used + 1e-12)
    {
      penalty_diag_stats_.yaw_clamp++;
    }

    costyaw = wei_yaw_rate_ * pen_used * pen_used * pen_used;
    const double dcost_domega = wei_yaw_rate_ * 6.0 * pen_used * pen_used * omega;
    const double q2 = q * q;

    const double domega_dvx = (ay * q - cross * 2.0 * vx) / q2;
    const double domega_dvy = (-ax * q - cross * 2.0 * vy) / q2;
    const double domega_dax = -vy / q;
    const double domega_day = vx / q;

    gradv(0) = dcost_domega * domega_dvx;
    gradv(1) = dcost_domega * domega_dvy;
    grada(0) = dcost_domega * domega_dax;
    grada(1) = dcost_domega * domega_day;
    return true;
  }

  void PolyTrajOptimizer::distanceSqrVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                                            Eigen::MatrixXd &gdp,
                                                            double &var)
  {
    int N = ps.cols() - 1;
    Eigen::MatrixXd dps = ps.rightCols(N) - ps.leftCols(N);
    Eigen::VectorXd dsqrs = dps.colwise().squaredNorm().transpose();
    // double dsqrsum = dsqrs.sum();
    double dquarsum = dsqrs.squaredNorm();
    // double dsqrmean = dsqrsum / N;
    double dquarmean = dquarsum / N;
    var = wei_sqrvar_ * (dquarmean);
    gdp.resize(3, N + 1);
    gdp.setZero();
    for (int i = 0; i <= N; i++)
    {
      if (i != 0)
      {
        gdp.col(i) += wei_sqrvar_ * (4.0 * (dsqrs(i - 1)) / N * dps.col(i - 1));
      }
      if (i != N)
      {
        gdp.col(i) += wei_sqrvar_ * (-4.0 * (dsqrs(i)) / N * dps.col(i));
      }
    }
    return;
  }

  void PolyTrajOptimizer::lengthVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                                       const int n,
                                                       Eigen::MatrixXd &gdp,
                                                       double &var)
  {
    int N = ps.cols() - 1;
    int M = N / n;
    Eigen::MatrixXd dps = ps.rightCols(N) - ps.leftCols(N);
    Eigen::VectorXd ds = dps.colwise().norm().transpose();
    Eigen::VectorXd ls(M), lsqrs(M);
    for (int i = 0; i < M; i++)
    {
      ls(i) = ds.segment(i * n, n).sum();
      lsqrs(i) = ls(i) * ls(i);
    }
    double lm = ls.mean();
    double lsqrm = lsqrs.mean();
    var = wei_sqrvar_ * (lsqrm - lm * lm) + 250.0 * M * lm;
    Eigen::VectorXd gdls = wei_sqrvar_ * 2.0 / M * (ls.array() - lm) + 250.0;
    Eigen::MatrixXd gdds = dps.colwise().normalized();
    gdp.resize(3, N + 1);
    gdp.setZero();
    for (int i = 0; i < M; i++)
    {
      gdp.block(0, i * n, 3, n) -= gdls(i) * gdds.block(0, i * n, 3, n);
      gdp.block(0, i * n + 1, 3, n) += gdls(i) * gdds.block(0, i * n, 3, n);
    }
    return;
  }

  /* helper functions */
  void PolyTrajOptimizer::setParam(const rclcpp::Node::SharedPtr &nh)
  {
    cps_num_prePiece_ = nh->declare_parameter("optimization/constraint_points_perPiece", -1);
    wei_obs_ = nh->declare_parameter("optimization/weight_obstacle", -1.0);
    wei_obs_soft_ = nh->declare_parameter("optimization/weight_obstacle_soft", -1.0);
    wei_swarm_ = nh->declare_parameter("optimization/weight_swarm", -1.0);
    wei_feas_ = nh->declare_parameter("optimization/weight_feasibility", -1.0);
    wei_yaw_rate_ = nh->declare_parameter("optimization/weight_yaw_rate", 0.0);
    wei_sqrvar_ = nh->declare_parameter("optimization/weight_sqrvariance", -1.0);
    wei_time_ = nh->declare_parameter("optimization/weight_time", -1.0);
    obs_clearance_ = nh->declare_parameter("optimization/obstacle_clearance", -1.0);
    obs_clearance_soft_ = nh->declare_parameter("optimization/obstacle_clearance_soft", -1.0);
    swarm_clearance_ = nh->declare_parameter("optimization/swarm_clearance", -1.0);
    max_vel_ = nh->declare_parameter("optimization/max_vel", -1.0);
    vel_tolerance_ = nh->declare_parameter("optimization/vel_tolerance", -1.0);
    max_acc_ = nh->declare_parameter("optimization/max_acc", -1.0);
    acc_tolerance_ = nh->declare_parameter("optimization/acc_tolerance", -1.0);
    max_jer_ = nh->declare_parameter("optimization/max_jer", -1.0);
    max_yaw_rate_ = nh->declare_parameter("optimization/max_yaw_rate", 0.8);
    yaw_rate_eps_ = nh->declare_parameter("optimization/yaw_rate_eps", 0.05);
    enable_astar_recover_ = nh->declare_parameter("optimization/enable_astar_recover", true);
    astar_recover_max_expand_ = nh->declare_parameter("optimization/astar_recover_max_expand", 8);
    astar_recover_los_downsample_ = nh->declare_parameter("optimization/astar_recover_los_downsample", true);
    max_restart_round_ = nh->declare_parameter("optimization/max_restart_round", 6);
    enable_penalty_clamp_ = nh->declare_parameter("optimization/enable_penalty_clamp", true);
    obs_violation_cap_ = nh->declare_parameter("optimization/obs_violation_cap", 0.8);
    obs_soft_violation_cap_ = nh->declare_parameter("optimization/obs_soft_violation_cap", 1.2);
    swarm_violation_cap_ = nh->declare_parameter("optimization/swarm_violation_cap", 1.0);
    dynamic_violation_cap_ = nh->declare_parameter("optimization/dynamic_violation_cap", 4.0);
    yaw_rate_violation_cap_ = nh->declare_parameter("optimization/yaw_rate_violation_cap", 4.0);
    enable_terrain_vel_boost_ = nh->declare_parameter("optimization/enable_terrain_vel_boost", true);
    terrain_vel_boost_lookahead_ = nh->declare_parameter("optimization/terrain_vel_boost_lookahead", 0.6);
    terrain_vel_boost_grade_cap_ = nh->declare_parameter("optimization/terrain_vel_boost_grade_cap", 0.35);
    terrain_vel_boost_gain_ = nh->declare_parameter("optimization/terrain_vel_boost_gain", 1.2);
    terrain_vel_boost_max_scale_ = nh->declare_parameter("optimization/terrain_vel_boost_max_scale", 1.8);
  }

  void PolyTrajOptimizer::setEnvironment(const GridMap::Ptr &map)
  {
    grid_map_ = map;

    a_star_.reset(new AStar);
    a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
  }

  void PolyTrajOptimizer::setControlPoints(const Eigen::MatrixXd &points)
  {
    cps_.points = points;
  }

  void PolyTrajOptimizer::setSwarmTrajs(SwarmTrajData *swarm_trajs_ptr) { swarm_trajs_ = swarm_trajs_ptr; }

  void PolyTrajOptimizer::setDroneId(const int drone_id) { drone_id_ = drone_id; }

  void PolyTrajOptimizer::setIfTouchGoal(const bool touch_goal) { touch_goal_ = touch_goal; }

  void PolyTrajOptimizer::setConstraintPoints(ConstraintPoints cps) { cps_ = cps; }

  void PolyTrajOptimizer::setUseMultitopologyTrajs(bool use_multitopology_trajs) { multitopology_data_.use_multitopology_trajs = use_multitopology_trajs; }

} // namespace diff_planner
