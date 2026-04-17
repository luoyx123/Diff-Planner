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
  double computePower(const ocs2::vector_t &state, const ocs2::vector_t &input, int choice = 0) const;

private:
  rclcpp::Node::SharedPtr node_;
  double p_{0.0};
  const double M = 25;
  const double J = 1.0;
  const double j = 905e-6;
  const double r = 0.065;
  const double R = 0.239;
  const double g = 9.8;
  const double kt = 0.3;
  const double Ra = 0.194;
  const double Vs = 24;
  const double n_down = 3591.0 / 187.0;
  const double n_up = 187.0 / 3591.0;
  const double theta = 40.0 * M_PI / 180.0;
  const double h = 0.4;
};

#endif
