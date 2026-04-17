#pragma once

#include <optimizer/poly_traj_utils.hpp>
#include <rclcpp/rclcpp.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <trajectory_generation_msgs/msg/ref_mpc.hpp>

#include <ocs2_core/reference/TargetTrajectories.h>
#include <ocs2_mpc/SystemObservation.h>
#include <ocs2_oc/oc_data/PrimalSolution.h>
#include <ocs2_sqp/SqpMpc.h>

#include <Eigen/Dense>

#include <memory>
#include <vector>

#include "tracking_manage/ocs2_sentry/SentryRobotInterface.h"
#include "tracking_manage/ocs2_sentry/common/SentryCommon.h"

class LocalPlanner {
public:
  void init(const rclcpp::Node::SharedPtr &node);

  void rcvGlobalTrajectory(const traj_utils::msg::PolyTraj::ConstSharedPtr &polytraj);
  bool hasGlobalTrajectory() const;

  void getFightTrackingTraj(const Eigen::Vector3d &robot_pos, double time_from_start, double robot_cur_yaw);
  int solveNMPC(const ocs2::vector_t &state);

  void getNMPCPredictXU(Eigen::Vector4d &predict_state) const;
  void getNMPCPredictionDeque(std::vector<ocs2::vector_t> &state_deque,
                              std::vector<ocs2::vector_t> &input_deque) const;

  const Eigen::Vector3d &targetPoint() const { return target_point_; }
  bool getGlobalTrajectoryFlag() const { return m_get_global_trajectory_; }
  void clearGlobalTrajectoryFlag() { m_get_global_trajectory_ = false; }

  int planning_horizon{10};
  double dt{0.1};
  std::vector<Eigen::Vector3d> reference_path;
  std::vector<Eigen::Vector3d> reference_velocity;
  std::vector<Eigen::Vector3d> reference_a;
  std::vector<double> reference_w;
  std::vector<Eigen::Vector3d> ref_trajectory;
  std::vector<Eigen::Vector3d> ref_velocity;
  std::vector<double> ref_speed;
  std::vector<double> ref_phi;
  std::vector<bool> ref_phi_change;
  std::vector<double> ref_w_temp;
  std::vector<double> ref_w;
  std::vector<int> tracking_low_check_flag;
  std::vector<double> reference_time;
  Eigen::Vector3d target_point_{Eigen::Vector3d::Zero()};

  rclcpp::Time start_tracking_time{0, 0, RCL_ROS_TIME};

private:
  struct DenseRef {
    std::vector<Eigen::Vector3d> pos;
    std::vector<Eigen::Vector3d> vel;
    std::vector<Eigen::Vector3d> acc;
    std::vector<double> yaw_rate;
    std::vector<double> t;
  };

  void rebuildMpcSolver();
  void buildDenseReference();
  size_t nearestDenseIndex(double t) const;
  void linearation(double time, double robot_cur_yaw);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("LocalPlanner")};
  rclcpp::Publisher<trajectory_generation_msgs::msg::RefMpc>::SharedPtr reference_state_pub_;

  std::shared_ptr<poly_traj::Trajectory> traj_;
  double traj_total_duration_{0.0};
  bool m_get_global_trajectory_{false};

  DenseRef dense_ref_;

  std::string task_file_;
  SentryRobotInterface mpc_interface_;
  std::shared_ptr<ocs2::SqpMpc> mpc_solver_;
  std::unique_ptr<ocs2::PrimalSolution> buffer_primal_solution_ptr_;
  ocs2::SystemObservation observation_;

  bool yaw_initialized_{false};
  double phi_0_{0.0};
  double ref_phi_0_{0.0};
  double ref2real_dis_{0.0};
  double speed_direction_{1.0};
};
