#ifndef _USE_MATH_DEFINES
#define _USE_MATH_DEFINES
#endif

#include "tracking_manage/ocs2_sentry/cost/SentryRobotPowerCost.h"

#include <cmath>

namespace {

double sign(double x) {
  return std::copysign(1.0, x);
}

}  // namespace

SentryRobotPowerCost::SentryRobotPowerCost(double p, const rclcpp::Node::SharedPtr &node) {
  p_ = p;
  node_ = node;
}

double SentryRobotPowerCost::computePower(const ocs2::vector_t &state,
                                          const ocs2::vector_t &input,
                                          int) const {
  SentryCommon sc;
  sc.R_inv << std::cos(state(3)), std::sin(state(3)), 0.0,
      -std::sin(state(3)), std::cos(state(3)), 0.0,
      0.0, 0.0, 1.0;
  sc.A << -std::sin(theta), -std::cos(theta), std::sin(theta), std::cos(theta),
      std::cos(theta), -std::sin(theta), -std::cos(theta), std::sin(theta),
      R, R, R, R;
  sc.C << M, 0.0, 0.0,
      0.0, M, 0.0,
      0.0, 0.0, J;
  sc.kinetic << state(2), 0.0, state(4);
  sc.dynamics << input(0), 0.0, input(1);
  sc.I << 0.2267496931766857 * input(1) - 1.7411814289455378 * input(0),
      0.2267496931766857 * input(1) - 2.0750592233043790 * input(0),
      1.7411814289455378 * input(0) + 0.2267496931766857 * input(1),
      2.0750592233043790 * input(0) + 0.2267496931766857 * input(1);
  sc.velocity << 0.2390000000000043 * state(4) - 0.6427876096865930 * state(2),
      0.2390000000000043 * state(4) - 0.7660444431189717 * state(2),
      0.6427876096865930 * state(2) + 0.2390000000000043 * state(4),
      0.7660444431189717 * state(2) + 0.2390000000000043 * state(4);
  sc.acceleration = sc.A.transpose() * sc.dynamics;

  const ocs2::vector_t sign_acceleration = sc.acceleration.cwiseSign();
  const ocs2::vector_t sign_a_velocity = sc.velocity.cwiseProduct(sign_acceleration);
  sc.power_a = kt * n_up * ((sc.velocity / r).cwiseProduct(sc.I)).cwiseAbs().sum();
  sc.power_Ra = Ra * (sc.I.cwiseProduct(sc.I)).cwiseAbs().sum();
  sc.power_k = M * (sc.acceleration.cwiseProduct(sc.velocity)).cwiseAbs().sum();
  sc.power_e = h * sign_a_velocity.cwiseProduct(sign_a_velocity).sum() / (r * r);
  sc.power_f1 = std::sin(M_PI / 2.0 - theta) * std::sin(M_PI / 2.0 - theta) *
                    (sc.force.cwiseProduct(sc.velocity)).array().abs().sum() -
                std::abs(std::sin(M_PI / 2.0 - theta) * std::sin(M_PI / 2.0 - theta) *
                         sc.force.cwiseProduct(sc.velocity).sum());
  sc.power_f2 = std::cos(M_PI / 2.0 - theta) * std::cos(M_PI / 2.0 - theta) *
                    (sc.force.cwiseProduct(sc.velocity)).array().abs().sum() -
                std::abs(std::cos(M_PI / 2.0 - theta) * std::cos(M_PI / 2.0 - theta) *
                         sc.force.cwiseProduct(sc.velocity).sum());

  const double power_all = sc.power_a + sc.power_Ra + sc.power_k;
  return p_ * power_all;
}

ocs2::scalar_t SentryRobotPowerCost::getValue(
    ocs2::scalar_t,
    const ocs2::vector_t &state,
    const ocs2::vector_t &input,
    const ocs2::TargetTrajectories &,
    const ocs2::PreComputation &) const {
  return computePower(state, input, 0);
}

ocs2::ScalarFunctionQuadraticApproximation SentryRobotPowerCost::getQuadraticApproximation(
    ocs2::scalar_t,
    const ocs2::vector_t &state,
    const ocs2::vector_t &input,
    const ocs2::TargetTrajectories &,
    const ocs2::PreComputation &) const {
  ocs2::ScalarFunctionQuadraticApproximation qa;
  qa.f = computePower(state, input, 0);
  qa.dfdx = ocs2::vector_t::Zero(state.size());
  qa.dfdx << 0, 0,
      0.01562 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) *
              (17.22 * input(0) - 2.242 * input(1)) +
          0.01562 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))) *
              (17.22 * input(0) + 2.242 * input(1)) +
          0.01562 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) *
              (24.46 * input(0) - 2.672 * input(1)) +
          0.01562 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) *
              (24.46 * input(0) + 2.672 * input(1)) +
          25.0 * input(0) * sign(input(0) * state(2)),
      0,
      0.01562 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) *
              (7.63 * input(0) + 0.8337 * input(1)) -
          0.01562 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) *
              (7.63 * input(0) - 0.8337 * input(1)) -
          0.01562 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) *
              (6.402 * input(0) - 0.8337 * input(1)) +
          0.01562 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))) *
              (6.402 * input(0) + 0.8337 * input(1));
  qa.dfdx *= p_;

  qa.dfdu = ocs2::vector_t::Zero(input.size());
  qa.dfdu
      << 5.694 * input(0) +
             0.01562 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) *
                 (17.22 * state(2) - 6.402 * state(4)) +
             0.01562 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))) *
                 (17.22 * state(2) + 6.402 * state(4)) +
             25.0 * state(2) * sign(input(0) * state(2)) +
             0.01562 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) *
                 (24.46 * state(2) - 7.63 * state(4)) +
             0.01562 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) *
                 (24.46 * state(2) + 7.63 * state(4)),
      0.07977 * input(1) -
          0.01562 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) *
              (2.672 * state(2) - 0.8337 * state(4)) +
          0.01562 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) *
              (2.672 * state(2) + 0.8337 * state(4)) -
          0.01562 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) *
              (2.242 * state(2) - 0.8337 * state(4)) +
          0.01562 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))) *
              (2.242 * state(2) + 0.8337 * state(4));
  qa.dfdu *= p_;

  qa.dfdxx = ocs2::matrix_t::Zero(state.size(), state.size());

  qa.dfduu = ocs2::matrix_t::Zero(input.size(), input.size());
  qa.dfduu << 5.694, 0, 0, 0.07977;
  qa.dfduu *= p_;

  qa.dfdux = ocs2::matrix_t::Zero(input.size(), state.size());
  qa.dfdux << 0, 0,
      0.382 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) +
          0.382 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) +
          0.269 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) +
          0.269 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))) +
          25.0 * sign(input(0) * state(2)),
      0,
      0.1192 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) -
          0.1192 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) -
          0.1 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) +
          0.1 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))),
      0, 0,
      0.04175 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) -
          0.04175 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) -
          0.03503 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) +
          0.03503 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1))),
      0,
      0.01303 * sign((2.075 * input(0) - 0.2267 * input(1)) * (11.79 * state(2) - 3.677 * state(4))) +
          0.01303 * sign((2.075 * input(0) + 0.2267 * input(1)) * (11.79 * state(2) + 3.677 * state(4))) +
          0.01303 * sign((9.889 * state(2) - 3.677 * state(4)) * (1.741 * input(0) - 0.2267 * input(1))) +
          0.01303 * sign((9.889 * state(2) + 3.677 * state(4)) * (1.741 * input(0) + 0.2267 * input(1)));
  qa.dfdux *= p_;

  return qa;
}
