#include "tracking_manage/ocs2_sentry/cost/SentryRobotPowerCost.h"

#include <cmath>

namespace {

double signNoZero(double x) {
  if (x > 0.0) {
    return 1.0;
  }
  if (x < 0.0) {
    return -1.0;
  }
  return 0.0;
}

}  // namespace

SentryRobotPowerCost::SentryRobotPowerCost(double p, const rclcpp::Node::SharedPtr &node)
    : node_(node), p_(p) {}

double SentryRobotPowerCost::computePower(const ocs2::vector_t &state,
                                          const ocs2::vector_t &input) const {
  // Keep the same compact power proxy used in trajectory_tracking.
  const double v = state(2);
  const double w = state(4);
  const double a = input(0);
  const double beta = input(1);

  const double term1 = 5.694 * a * a + 0.07977 * beta * beta;
  const double term2 = 25.0 * std::abs(v * a);
  const double term3 = 0.25 * std::abs(w * beta);
  return p_ * (term1 + term2 + term3);
}

ocs2::scalar_t SentryRobotPowerCost::getValue(
    ocs2::scalar_t,
    const ocs2::vector_t &state,
    const ocs2::vector_t &input,
    const ocs2::TargetTrajectories &,
    const ocs2::PreComputation &) const {
  return computePower(state, input);
}

ocs2::ScalarFunctionQuadraticApproximation SentryRobotPowerCost::getQuadraticApproximation(
    ocs2::scalar_t,
    const ocs2::vector_t &state,
    const ocs2::vector_t &input,
    const ocs2::TargetTrajectories &,
    const ocs2::PreComputation &) const {
  ocs2::ScalarFunctionQuadraticApproximation qa;
  qa.f = computePower(state, input);

  qa.dfdx = ocs2::vector_t::Zero(state_dim);
  qa.dfdu = ocs2::vector_t::Zero(input_dim);
  qa.dfdxx = ocs2::matrix_t::Zero(state_dim, state_dim);
  qa.dfduu = ocs2::matrix_t::Zero(input_dim, input_dim);
  qa.dfdux = ocs2::matrix_t::Zero(input_dim, state_dim);

  qa.dfdx(2) = p_ * 25.0 * std::abs(input(0)) * signNoZero(state(2));
  qa.dfdx(4) = p_ * 0.25 * std::abs(input(1)) * signNoZero(state(4));

  qa.dfdu(0) = p_ * (2.0 * 5.694 * input(0) + 25.0 * std::abs(state(2)) * signNoZero(input(0)));
  qa.dfdu(1) = p_ * (2.0 * 0.07977 * input(1) + 0.25 * std::abs(state(4)) * signNoZero(input(1)));

  qa.dfduu(0, 0) = p_ * 2.0 * 5.694;
  qa.dfduu(1, 1) = p_ * 2.0 * 0.07977;

  return qa;
}
