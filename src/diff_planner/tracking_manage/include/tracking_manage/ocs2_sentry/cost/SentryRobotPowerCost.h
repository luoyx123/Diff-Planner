#ifndef TRACKING_MANAGE_POWER_COST_H_
#define TRACKING_MANAGE_POWER_COST_H_

#include <ocs2_core/cost/StateInputCost.h>
#include <rclcpp/rclcpp.hpp>

#include "tracking_manage/ocs2_sentry/common/SentryCommon.h"

class SentryRobotPowerCost : public ocs2::StateInputCost {
public:
  SentryRobotPowerCost(double p, const rclcpp::Node::SharedPtr &node);
  ~SentryRobotPowerCost() override = default;

  SentryRobotPowerCost *clone() const override { return new SentryRobotPowerCost(*this); }

  bool isActive(ocs2::scalar_t) const override { return true; }
  ocs2::scalar_t getValue(ocs2::scalar_t time,
                          const ocs2::vector_t &state,
                          const ocs2::vector_t &input,
                          const ocs2::TargetTrajectories &targetTrajectories,
                          const ocs2::PreComputation &preComp) const override;

  ocs2::ScalarFunctionQuadraticApproximation getQuadraticApproximation(
      ocs2::scalar_t time,
      const ocs2::vector_t &state,
      const ocs2::vector_t &input,
      const ocs2::TargetTrajectories &targetTrajectories,
      const ocs2::PreComputation &preComp) const override;

private:
  double computePower(const ocs2::vector_t &state, const ocs2::vector_t &input) const;

private:
  rclcpp::Node::SharedPtr node_;
  double p_{0.0};
};

#endif
