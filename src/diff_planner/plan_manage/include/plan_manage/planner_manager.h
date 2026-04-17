#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <optimizer/poly_traj_optimizer.h>
#include <traj_utils/msg/data_disp.hpp>
#include <path_searching/dyn_a_star.h>
#include <plan_env/grid_map.h>
#include <traj_utils/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/planning_visualization.h>
#include <optimizer/poly_traj_utils.hpp>

namespace diff_planner
{

  // Fast Planner Manager
  // Key algorithms of mapping and planning are called

  class DiffPlannerManager
  {
    // SECTION stable
  public:
    DiffPlannerManager();
    ~DiffPlannerManager();

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /* main planning interface */
    void initPlanModules(const rclcpp::Node::SharedPtr &nh, PlanningVisualization::Ptr vis = NULL);
    bool computeInitState(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &local_target_pt,
        const Eigen::Vector3d &local_target_vel, const bool flag_polyInit,
        const bool flag_randomPolyTraj, const double &ts, poly_traj::MinJerkOpt &initMJO);
    bool reboundReplan(
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const Eigen::Vector3d &end_pt,
        const Eigen::Vector3d &end_vel, const bool flag_polyInit,
        const bool flag_randomPolyTraj, const bool touch_goal);
    bool planGlobalTrajWaypoints(
        const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
        const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);
    std::vector<Eigen::Vector3d> pruneAstarPath(const std::vector<Eigen::Vector3d> &astar_path);
    bool isLineOfSightFree(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2);
    void getLocalTarget(
        const double planning_horizen,
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &global_end_pt,
        Eigen::Vector3d &local_target_pos, Eigen::Vector3d &local_target_vel,
        bool &touch_goal);
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    bool checkCollision(int drone_id);
    bool setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal);
    inline double getSwarmClearance(void) { return ploy_traj_opt_->get_swarm_clearance_(); }
    inline int getCpsNumPrePiece(void) { return ploy_traj_opt_->get_cps_num_prePiece_(); }
    // inline PtsChk_t getPtsCheck(void) { return ploy_traj_opt_->get_pts_check_(); }

    PlanParameters pp_;
    GridMap::Ptr grid_map_;
    TrajContainer traj_;
    AStar::Ptr a_star_;

  private:
    rclcpp::Node::SharedPtr node_;
    PlanningVisualization::Ptr visualization_;

    PolyTrajOptimizer::Ptr ploy_traj_opt_;

    int max_init_piece_num_{64};
    int max_global_waypoint_num_{64};
    bool enable_turn_time_allocation_{true};
    double turn_time_k_dist_{1.0};
    double turn_time_k_yaw_{0.5};
    double turn_time_vmax_{1.0};
    double turn_time_amax_{1.0};
    double turn_time_min_piece_dt_{0.08};
    bool use_real_start_state_for_global_{true};
    bool enable_relaxed_init_minco_{true};
    double relaxed_init_time_scale_{1.15};
    bool enable_frontend_time_debug_{false};
    bool enable_terrain_speedup_{true};
    double terrain_speedup_lookahead_{0.6};
    double terrain_speedup_grade_cap_{0.35};
    double terrain_speedup_gain_{1.2};
    double terrain_speedup_max_scale_{1.8};
    double max_step_up_height_{0.15};
    double max_step_down_height_{0.03};
    bool enable_terrain_launch_boost_{true};
    double terrain_launch_boost_min_uphill_grade_{0.10};
    double terrain_launch_boost_max_scale_{2.2};
    double terrain_launch_boost_low_speed_thresh_{0.25};

    // Pre-allocated buffers for high-frequency replanning to avoid heap churn.
    Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::ColMajor, 3, 255> init_innerPs_buf_;
    Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 256, 1> init_piece_dur_buf_;
    Eigen::Matrix<double, 3, Eigen::Dynamic, Eigen::ColMajor, 3, 255> global_innerPts_buf_;
    Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 256, 1> global_time_vec_buf_;

    int continous_failures_count_{0};

    double queryTerrainHeight(double x, double y) const;
    double computeUphillSpeedScale(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    double computeLaunchBoostScale(const Eigen::Vector3d &from,
                                   const Eigen::Vector3d &to,
                                   const Eigen::Vector3d &start_vel) const;

  public:
    typedef unique_ptr<DiffPlannerManager> Ptr;

    // !SECTION
  };
} // namespace diff_planner

#endif
