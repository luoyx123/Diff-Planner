#include "tracking_manage/ocs2_sentry/SentryRobotInterface.h"

#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>
#include <ocs2_ddp/DDP_Settings.h>

#include <boost/filesystem.hpp>

#include <stdexcept>

void SentryRobotInterface::init(const std::string &task_file,
                                const rclcpp::Node::SharedPtr &node)
{
  node_ = node;
  boost::filesystem::path task_file_path(task_file);
  if (!boost::filesystem::exists(task_file_path))
  {
    throw std::invalid_argument("[SentryRobotInterface] Task file not found: " + task_file_path.string());
  }

  ocs2::loadData::loadEigenMatrix(task_file, "initialState", initial_state_);
  ddp_settings_ = ocs2::ddp::loadSettings(task_file, "ddp");
  sqp_settings_ = ocs2::sqp::loadSettings(task_file, "sqp");
  mpc_settings_ = ocs2::mpc::loadSettings(task_file, "mpc");
  rollout_settings_ = ocs2::rollout::loadSettings(task_file, "rollout");

  setupOptimalControlProblem(task_file);
}

void SentryRobotInterface::setupOptimalControlProblem(const std::string &task_file)
{
  reference_manager_ptr_ = std::make_shared<ocs2::ReferenceManager>();

  ocs2::matrix_t Q(state_dim, state_dim);
  ocs2::matrix_t R(input_dim, input_dim);
  ocs2::matrix_t Qf(state_dim, state_dim);
  ocs2::matrix_t p(2, 2);
  ocs2::loadData::loadEigenMatrix(task_file, "Q", Q);
  ocs2::loadData::loadEigenMatrix(task_file, "R", R);
  ocs2::loadData::loadEigenMatrix(task_file, "Q_final", Qf);
  ocs2::loadData::loadEigenMatrix(task_file, "p", p);

  problem_.dynamicsPtr = std::make_unique<SentrySystemDynamics>();
  problem_.costPtr->add("cost", std::make_unique<ocs2::QuadraticStateInputCost>(Q, R));
  problem_.finalCostPtr->add("finalCost", std::make_unique<ocs2::QuadraticStateCost>(Qf));

  if (p(1, 1) != 0.0)
  {
    problem_.costPtr->add("powercost", std::make_unique<SentryRobotPowerCost>(p(0, 0), node_));
  }

  ocs2::RelaxedBarrierPenalty::Config barrier_penalty_cfg(0.18, 0.01);
  auto state_input_soft_constraint = std::make_unique<ocs2::StateInputSoftConstraint>(
      std::make_unique<SentryStateInputConstraint>(),
      std::make_unique<ocs2::RelaxedBarrierPenalty>(barrier_penalty_cfg));
  problem_.softConstraintPtr->add("stateInputBounds", std::move(state_input_soft_constraint));

  rollout_ptr_ = std::make_unique<ocs2::TimeTriggeredRollout>(*problem_.dynamicsPtr, rollout_settings_);
  initializer_ptr_ = std::make_unique<ocs2::DefaultInitializer>(input_dim);
}
