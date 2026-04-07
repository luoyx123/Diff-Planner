#include "traj_tracking/ocs2_sentry/SentryRobotInterface.h"

#include <ocs2_core/cost/QuadraticStateCost.h>
#include <ocs2_core/cost/QuadraticStateInputCost.h>
#include <ocs2_core/initialization/OperatingPoints.h>
#include <ocs2_core/misc/LoadData.h>
#include <ocs2_core/soft_constraint/StateInputSoftConstraint.h>

#include <filesystem>
#include <stdexcept>

#include "traj_tracking/ocs2_sentry/cost/SentryRobotQuadraticTrackingCost.h"

void SentryRobotInterface::init(const std::string &task_file)
{
  if (!std::filesystem::exists(task_file))
  {
    throw std::invalid_argument("[SentryRobotInterface] Task file not found: " + task_file);
  }

  ocs2::loadData::loadEigenMatrix(task_file, "initialState", initial_state_);
  sqp_settings_ = ocs2::sqp::loadSettings(task_file, "sqp");
  mpc_settings_ = ocs2::mpc::loadSettings(task_file, "mpc");
  rollout_settings_ = ocs2::rollout::loadSettings(task_file, "rollout");

  setupOptimalControlProblem(task_file);
}

void SentryRobotInterface::setupOptimalControlProblem(const std::string &task_file)
{
  reference_manager_ptr_ = std::make_shared<ocs2::ReferenceManager>();

  ocs2::matrix_t Q(4, 4);
  ocs2::matrix_t R(2, 2);
  ocs2::matrix_t Qf(4, 4);
  ocs2::loadData::loadEigenMatrix(task_file, "Q", Q);
  ocs2::loadData::loadEigenMatrix(task_file, "R", R);
  ocs2::loadData::loadEigenMatrix(task_file, "Q_final", Qf);

  problem_.dynamicsPtr = std::make_unique<SentrySystemDynamics>();
  problem_.costPtr->add("cost", std::make_unique<SentryRobotStateInputQuadraticCost>(Q, R));
  problem_.finalCostPtr->add("finalCost", std::make_unique<SentryRobotStateFinalQuadraticCost>(Qf));

  ocs2::RelaxedBarrierPenalty::Config barrier_penalty_cfg(0.1, 0.05);
  auto state_input_soft_constraint = std::make_unique<ocs2::StateInputSoftConstraint>(
      std::make_unique<SentryStateInputConstraint>(),
      std::make_unique<ocs2::RelaxedBarrierPenalty>(barrier_penalty_cfg));
  problem_.softConstraintPtr->add("stateInputBounds", std::move(state_input_soft_constraint));

  rollout_ptr_ = std::make_unique<ocs2::TimeTriggeredRollout>(*problem_.dynamicsPtr, rollout_settings_);
  initializer_ptr_ = std::make_unique<ocs2::DefaultInitializer>(2);
}
