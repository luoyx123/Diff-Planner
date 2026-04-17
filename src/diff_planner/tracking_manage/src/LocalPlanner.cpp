#include "tracking_manage/LocalPlanner.h"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

void LocalPlanner::init(const rclcpp::Node::SharedPtr &node) {
  node_ = node;

  // Keep key parameter names aligned with the legacy tracking package.
  planning_horizon = node_->declare_parameter("planning_horizon", 20);
  dt = node_->declare_parameter("dt", 0.1);
  node_->declare_parameter("local_v_max", 6.0);
  node_->declare_parameter("local_a_max", 6.0);
  node_->declare_parameter("local_w_max", 8.0);
  node_->declare_parameter("local_j_max", 8.0);
  node_->declare_parameter("local_vxtl_max", 1.8);
  node_->declare_parameter("local_axtl_max", 2.0);
  node_->declare_parameter("local_wxtl_max", 4.0);
  node_->declare_parameter("local_jxtl_max", 3.0);
  node_->declare_parameter("rho_", 1.0);
  node_->declare_parameter("rhoN_", 2.0);

  task_file_ = node_->declare_parameter("taskFile", std::string(""));
  if (task_file_.empty()) {
    task_file_ = ament_index_cpp::get_package_share_directory("tracking_manage") + "/cfg/task.info";
  }

  mpc_interface_.init(task_file_, node_);
  buffer_primal_solution_ptr_ = std::make_unique<ocs2::PrimalSolution>();
  reference_state_pub_ =
      node_->create_publisher<trajectory_generation_msgs::msg::RefMpc>("/ref_state", 10);
  rebuildMpcSolver();
}

void LocalPlanner::rebuildMpcSolver() {
  mpc_solver_ = std::make_shared<ocs2::SqpMpc>(
      mpc_interface_.mpcSettings(), mpc_interface_.sqpSettings(),
      mpc_interface_.getOptimalControlProblem(), mpc_interface_.getInitializer());
}

void LocalPlanner::rcvGlobalTrajectory(const traj_utils::msg::PolyTraj::ConstSharedPtr &polytraj) {
  if (polytraj->order != 5) {
    RCLCPP_ERROR(logger_, "[tracking_manage] Only support PolyTraj order=5, got %u", polytraj->order);
    return;
  }
  if (polytraj->duration.empty()) {
    RCLCPP_WARN(logger_, "[tracking_manage] Empty trajectory received.");
    return;
  }
  if (polytraj->duration.size() * 6 != polytraj->coef_x.size() ||
      polytraj->duration.size() * 6 != polytraj->coef_y.size() ||
      polytraj->duration.size() * 6 != polytraj->coef_z.size()) {
    RCLCPP_ERROR(logger_, "[tracking_manage] Invalid PolyTraj coefficient size.");
    return;
  }

  const int piece_num = static_cast<int>(polytraj->duration.size());
  std::vector<double> dura(piece_num);
  std::vector<poly_traj::CoefficientMat> coeff(piece_num);

  for (int i = 0; i < piece_num; ++i) {
    const int idx = i * 6;
    coeff[i].row(0) << polytraj->coef_x[idx + 0], polytraj->coef_x[idx + 1], polytraj->coef_x[idx + 2],
        polytraj->coef_x[idx + 3], polytraj->coef_x[idx + 4], polytraj->coef_x[idx + 5];
    coeff[i].row(1) << polytraj->coef_y[idx + 0], polytraj->coef_y[idx + 1], polytraj->coef_y[idx + 2],
        polytraj->coef_y[idx + 3], polytraj->coef_y[idx + 4], polytraj->coef_y[idx + 5];
    coeff[i].row(2) << polytraj->coef_z[idx + 0], polytraj->coef_z[idx + 1], polytraj->coef_z[idx + 2],
        polytraj->coef_z[idx + 3], polytraj->coef_z[idx + 4], polytraj->coef_z[idx + 5];
    dura[i] = polytraj->duration[i];
  }

  traj_ = std::make_shared<poly_traj::Trajectory>(dura, coeff);
  traj_total_duration_ = traj_->getTotalDuration();
  start_tracking_time = node_->now();

  buildDenseReference();

  yaw_initialized_ = false;
  m_get_global_trajectory_ = true;
  if (!reference_path.empty()) {
    target_point_ = reference_path.back();
  }

  RCLCPP_INFO(logger_, "[tracking_manage] Receive global trajectory, piece=%d, T=%.3f", piece_num,
              traj_total_duration_);
}

void LocalPlanner::buildDenseReference() {
  dense_ref_.pos.clear();
  dense_ref_.vel.clear();
  dense_ref_.acc.clear();
  dense_ref_.yaw_rate.clear();
  dense_ref_.t.clear();

  reference_path.clear();
  reference_velocity.clear();
  reference_a.clear();
  reference_w.clear();

  const int n = std::max(1, static_cast<int>(std::ceil(traj_total_duration_ / dt)));
  dense_ref_.pos.reserve(static_cast<size_t>(n + 1));
  dense_ref_.vel.reserve(static_cast<size_t>(n + 1));
  dense_ref_.acc.reserve(static_cast<size_t>(n + 1));
  dense_ref_.yaw_rate.reserve(static_cast<size_t>(n + 1));
  dense_ref_.t.reserve(static_cast<size_t>(n + 1));

  for (int i = 0; i <= n; ++i) {
    const double t = std::min(traj_total_duration_, i * dt);
    const Eigen::Vector3d p = traj_->getPos(t);
    const Eigen::Vector3d v = traj_->getVel(t);
    const Eigen::Vector3d a = traj_->getAcc(t);

    const double vv = v.x() * v.x() + v.y() * v.y();
    double w = 0.0;
    if (vv > 1e-6) {
      w = (v.x() * a.y() - v.y() * a.x()) / vv;
    }

    dense_ref_.t.push_back(t);
    dense_ref_.pos.push_back(p);
    dense_ref_.vel.push_back(v);
    dense_ref_.acc.push_back(a);
    dense_ref_.yaw_rate.push_back(w);
    reference_path.push_back(p);
    reference_velocity.push_back(v);
    reference_a.push_back(a);
    reference_w.push_back(w);
  }
}

bool LocalPlanner::hasGlobalTrajectory() const {
  return traj_ != nullptr && !dense_ref_.pos.empty();
}

size_t LocalPlanner::nearestDenseIndex(double t) const {
  if (dense_ref_.t.empty()) {
    return 0;
  }
  const double t_clamped = std::clamp(t, 0.0, traj_total_duration_);
  auto it = std::lower_bound(dense_ref_.t.begin(), dense_ref_.t.end(), t_clamped);
  if (it == dense_ref_.t.end()) {
    return dense_ref_.t.size() - 1;
  }
  return static_cast<size_t>(std::distance(dense_ref_.t.begin(), it));
}

void LocalPlanner::linearation(double time, double robot_cur_yaw) {
  ref_phi.clear();
  ref_speed.clear();
  ref_w.clear();
  ref_trajectory.clear();
  ref_velocity.clear();
  reference_time.clear();
  ref_phi_change.clear();
  ref_w_temp.clear();

  ref_phi.reserve(static_cast<size_t>(planning_horizon));
  ref_speed.reserve(static_cast<size_t>(planning_horizon));
  ref_w.reserve(static_cast<size_t>(planning_horizon));
  ref_trajectory.reserve(static_cast<size_t>(planning_horizon));
  ref_velocity.reserve(static_cast<size_t>(planning_horizon));
  reference_time.reserve(static_cast<size_t>(planning_horizon));
  ref_phi_change.reserve(static_cast<size_t>(planning_horizon));
  ref_w_temp.reserve(static_cast<size_t>(planning_horizon));

  for (int i = 0; i < planning_horizon; ++i) {
    const double tk_raw = std::max(0.0, time + i * dt);
    const double tk_sample = std::min(traj_total_duration_, tk_raw);
    const size_t id = nearestDenseIndex(tk_sample);

    ref_trajectory.push_back(reference_path[id]);
    ref_velocity.push_back(reference_velocity[id]);
    ref_w_temp.push_back(reference_w[id]);
    // Keep horizon time strictly increasing even after sampling saturates at
    // trajectory end. This avoids MPC horizon collapse near/after final knot.
    reference_time.push_back(tk_raw);
    ref_phi_change.push_back(false);
  }

  double phi;
  double last_phi = robot_cur_yaw;
  for (int i = 0; i < planning_horizon; ++i) {
    phi = std::atan2(ref_velocity[static_cast<size_t>(i)](1), ref_velocity[static_cast<size_t>(i)](0));
    const double speed_norm = std::hypot(ref_velocity[static_cast<size_t>(i)](0), ref_velocity[static_cast<size_t>(i)](1));

    double w_fix = 0.0;
    if (i == 0) {
      if (phi - robot_cur_yaw > M_PI) {
        phi -= 2.0 * M_PI;
      }
      if (phi - robot_cur_yaw < -M_PI) {
        phi += 2.0 * M_PI;
      }
      phi_0_ = phi;
      ref_phi_0_ = robot_cur_yaw;

      if (robot_cur_yaw - phi > M_PI_2) {
        ref_phi.push_back(phi + M_PI);
        speed_direction_ = -1.0;
        ref_speed.push_back(-speed_norm);
        ref_w.push_back(ref_w_temp[static_cast<size_t>(i)] + w_fix);
      } else if (robot_cur_yaw - phi < -M_PI_2) {
        ref_phi.push_back(phi - M_PI);
        speed_direction_ = -1.0;
        ref_speed.push_back(-speed_norm);
        const double delta_phi = ref_phi.back() - robot_cur_yaw;
        w_fix = delta_phi / 0.16;
        ref_w.push_back(ref_w_temp[static_cast<size_t>(i)] + w_fix);
      } else {
        ref_phi.push_back(phi);
        speed_direction_ = 1.0;
        ref_speed.push_back(speed_norm);
        const double delta_phi = ref_phi.back() - robot_cur_yaw;
        w_fix = delta_phi / 0.16;
        ref_w.push_back(ref_w_temp[static_cast<size_t>(i)] + w_fix);
      }
    } else {
      if (phi - last_phi > M_PI) {
        phi -= 2.0 * M_PI;
      } else if (phi - last_phi < -M_PI) {
        phi += 2.0 * M_PI;
      }

      if (ref_phi[static_cast<size_t>(i - 1)] - phi > M_PI_2) {
        ref_phi.push_back(phi + M_PI);
      } else if (ref_phi[static_cast<size_t>(i - 1)] - phi < -M_PI_2) {
        ref_phi.push_back(phi - M_PI);
      } else {
        ref_phi.push_back(phi);
      }
      ref_speed.push_back(speed_direction_ * speed_norm);
      ref_w.push_back(ref_w_temp[static_cast<size_t>(i)] + w_fix);
    }

    last_phi = phi;
  }
}

void LocalPlanner::getFightTrackingTraj(const Eigen::Vector3d &state, double time,
                                        double robot_cur_yaw) {
  if (reference_path.size() < 2) {
    return;
  }

  const int approx_index = std::clamp(static_cast<int>(time / dt), 0,
                                      static_cast<int>(reference_path.size()) - 1);
  const auto &approx_ref = reference_path[static_cast<size_t>(approx_index)];
  const double approx_dx = state.x() - approx_ref.x();
  const double approx_dy = state.y() - approx_ref.y();
  const double approx_dis_sq = approx_dx * approx_dx + approx_dy * approx_dy;

  bool used_reset_time = false;
  if (approx_dis_sq > 0.16) {
    double min_dis_sq = std::numeric_limits<double>::max();
    int min_id = 0;
    for (int i = 0; i < static_cast<int>(reference_path.size()); ++i) {
      const double dx = state.x() - reference_path[static_cast<size_t>(i)](0);
      const double dy = state.y() - reference_path[static_cast<size_t>(i)](1);
      const double d2 = dx * dx + dy * dy;
      if (d2 < min_dis_sq) {
        min_dis_sq = d2;
        min_id = i;
      }
    }
    const double reset_time = min_id * dt;
    linearation(reset_time, robot_cur_yaw);
    start_tracking_time = start_tracking_time + rclcpp::Duration::from_seconds(time - reset_time);
    used_reset_time = true;
  } else {
    linearation(time, robot_cur_yaw);
  }

  if (ref_trajectory.empty()) {
    return;
  }

  const double dis = (state - ref_trajectory.front()).norm();
  ref2real_dis_ = dis;

  if (dis > 0.4 && !used_reset_time) {
    double min_dis = std::numeric_limits<double>::max();
    int min_id = 0;
    for (int i = 0; i < static_cast<int>(reference_path.size()); ++i) {
      const double dx = state(0) - reference_path[static_cast<size_t>(i)](0);
      const double dy = state(1) - reference_path[static_cast<size_t>(i)](1);
      const double d2 = dx * dx + dy * dy;
      if (d2 < min_dis) {
        min_dis = d2;
        min_id = i;
      }
    }
    const double reset_time = min_id * dt;
    linearation(reset_time, robot_cur_yaw);
    start_tracking_time = start_tracking_time + rclcpp::Duration::from_seconds(time - reset_time);
    tracking_low_check_flag.insert(tracking_low_check_flag.begin(), 1);
  } else {
    tracking_low_check_flag.insert(tracking_low_check_flag.begin(), 0);
  }

  if (tracking_low_check_flag.size() > 10) {
    tracking_low_check_flag.pop_back();
  }
}

int LocalPlanner::solveNMPC(const ocs2::vector_t &state) {
  if (!mpc_solver_ || ref_trajectory.empty() || reference_time.empty()) {
    return 0;
  }

  // MPC must use the same time base as target trajectories (tracking-relative time).
  observation_.time = reference_time.front();

  ocs2::scalar_array_t desired_time_trajectory(static_cast<size_t>(planning_horizon));
  ocs2::vector_array_t desired_state_trajectory(static_cast<size_t>(planning_horizon));
  ocs2::vector_array_t desired_input_trajectory(static_cast<size_t>(planning_horizon));

  if (reference_state_pub_) {
    trajectory_generation_msgs::msg::RefMpc ref_mpc_msg;
    ref_mpc_msg.ref_x = static_cast<float>(ref_trajectory.front()(0));
    ref_mpc_msg.ref_y = static_cast<float>(ref_trajectory.front()(1));
    ref_mpc_msg.ref_v = static_cast<float>(ref_speed.front());
    ref_mpc_msg.ref_phi = static_cast<float>(ref_phi.front());
    ref_mpc_msg.ref_theta = static_cast<float>(ref_phi.front());
    ref_mpc_msg.ref_yaw_w = static_cast<float>(ref_w.front());
    ref_mpc_msg.speed_direction = static_cast<int32_t>(speed_direction_);
    ref_mpc_msg.dis = static_cast<float>(ref2real_dis_);
    ref_mpc_msg.phi_0 = static_cast<float>(phi_0_);
    ref_mpc_msg.ref_phi_0 = static_cast<float>(ref_phi_0_);
    reference_state_pub_->publish(ref_mpc_msg);
  }

  for (int i = 0; i < planning_horizon; ++i) {
    ocs2::vector_t reference_state(state_dim);
    reference_state << ref_trajectory[static_cast<size_t>(i)](0),
        ref_trajectory[static_cast<size_t>(i)](1),
        ref_speed[static_cast<size_t>(i)],
        ref_phi[static_cast<size_t>(i)],
        ref_w[static_cast<size_t>(i)];

    desired_state_trajectory[static_cast<size_t>(i)] = reference_state;
    desired_time_trajectory[static_cast<size_t>(i)] = reference_time[static_cast<size_t>(i)];
    desired_input_trajectory[static_cast<size_t>(i)] = Eigen::VectorXd::Zero(input_dim);
  }

  ocs2::TargetTrajectories target_trajectories(desired_time_trajectory, desired_state_trajectory,
                                                desired_input_trajectory);
  mpc_interface_.getReferenceManagerPtr()->setTargetTrajectories(target_trajectories);
  mpc_solver_->getSolverPtr()->setReferenceManager(mpc_interface_.getReferenceManagerPtr());

  ocs2::vector_t state_for_solver = state;
  state_for_solver(2) = speed_direction_ * state_for_solver(2);

  observation_.state = state_for_solver;
  const bool ok = mpc_solver_->run(observation_.time, observation_.state);
  if (!ok) {
    return 0;
  }

  const ocs2::scalar_t final_time = observation_.time + mpc_solver_->settings().solutionTimeWindow_;
  mpc_solver_->getSolverPtr()->getPrimalSolution(final_time, buffer_primal_solution_ptr_.get());
  return 1;
}

void LocalPlanner::getNMPCPredictXU(Eigen::Vector4d &predict_state) const {
  predict_state.setZero();
  if (!buffer_primal_solution_ptr_ || buffer_primal_solution_ptr_->stateTrajectory_.size() < 2 ||
      buffer_primal_solution_ptr_->inputTrajectory_.empty()) {
    return;
  }

  predict_state(0) = buffer_primal_solution_ptr_->stateTrajectory_[1](2);
  predict_state(1) = buffer_primal_solution_ptr_->stateTrajectory_[1](3);
  predict_state(2) = buffer_primal_solution_ptr_->inputTrajectory_[0](0);
  predict_state(3) = buffer_primal_solution_ptr_->stateTrajectory_[1](4);
}

void LocalPlanner::getNMPCPredictionDeque(std::vector<ocs2::vector_t> &state_deque,
                                          std::vector<ocs2::vector_t> &input_deque) const {
  state_deque.clear();
  input_deque.clear();
  if (!buffer_primal_solution_ptr_) {
    return;
  }

  state_deque = buffer_primal_solution_ptr_->stateTrajectory_;
  input_deque = buffer_primal_solution_ptr_->inputTrajectory_;
}
