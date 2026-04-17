#pragma once

#include <ocs2_core/Types.h>
#include <ocs2_core/initialization/DefaultInitializer.h>
#include <ocs2_core/initialization/Initializer.h>
#include <ocs2_core/penalties/Penalties.h>
#include <ocs2_ddp/DDP_Settings.h>
#include <ocs2_mpc/MPC_Settings.h>
#include <ocs2_oc/oc_problem/OptimalControlProblem.h>
#include <ocs2_oc/rollout/TimeTriggeredRollout.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <ocs2_sqp/SqpSettings.h>

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>

#include "tracking_manage/ocs2_sentry/common/SentryCommon.h"
#include "tracking_manage/ocs2_sentry/constraint/SentryRobotStateInputConstraint.h"
#include "tracking_manage/ocs2_sentry/cost/SentryRobotPowerCost.h"
#include "tracking_manage/ocs2_sentry/dynamics/SentryRobotDynamtics.h"

class SentryRobotInterface
{
public:
  SentryRobotInterface() = default;
  ~SentryRobotInterface() = default;

  void init(const std::string &task_file, const rclcpp::Node::SharedPtr &node);

  const ocs2::vector_t &getInitialState() const { return initial_state_; }
  ocs2::mpc::Settings &mpcSettings() { return mpc_settings_; }
  ocs2::ddp::Settings &ddpSettings() { return ddp_settings_; }
  ocs2::sqp::Settings &sqpSettings() { return sqp_settings_; }

  const ocs2::OptimalControlProblem &getOptimalControlProblem() const { return problem_; }
  std::shared_ptr<ocs2::ReferenceManager> getReferenceManagerPtr() const { return reference_manager_ptr_; }
  const ocs2::RolloutBase &getRollout() const { return *rollout_ptr_; }
  const ocs2::Initializer &getInitializer() const { return *initializer_ptr_; }

private:
  void setupOptimalControlProblem(const std::string &task_file);

private:
  rclcpp::Node::SharedPtr node_;
  ocs2::mpc::Settings mpc_settings_;
  ocs2::ddp::Settings ddp_settings_;
  ocs2::sqp::Settings sqp_settings_;
  ocs2::rollout::Settings rollout_settings_;

  std::shared_ptr<ocs2::ReferenceManager> reference_manager_ptr_;
  std::unique_ptr<ocs2::RolloutBase> rollout_ptr_;
  std::unique_ptr<ocs2::Initializer> initializer_ptr_;
  ocs2::vector_t initial_state_{state_dim};

public:
  ocs2::OptimalControlProblem problem_;
};
