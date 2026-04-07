#include "traj_tracking/ocs2_sentry/dynamics/SentryRobotDynamtics.h"

#include <cmath>

ocs2::vector_t SentrySystemDynamics::computeFlowMap(ocs2::scalar_t,
                                                    const ocs2::vector_t &state,
                                                    const ocs2::vector_t &input,
                                                    const ocs2::PreComputation &)
{
  // state: [x, y, v, yaw], input: [a, w]
  ocs2::vector_t state_derivative(STATE_DIM);
  state_derivative(0) = state(2) * std::cos(state(3));
  state_derivative(1) = state(2) * std::sin(state(3));
  state_derivative(2) = input(0);
  state_derivative(3) = input(1);
  return state_derivative;
}

ocs2::VectorFunctionLinearApproximation SentrySystemDynamics::linearApproximation(
    ocs2::scalar_t t,
    const ocs2::vector_t &x,
    const ocs2::vector_t &u,
    const ocs2::PreComputation &preComp)
{
  ocs2::VectorFunctionLinearApproximation dynamics;
  dynamics.f = computeFlowMap(t, x, u, preComp);

  ocs2::matrix_t &dfdx = dynamics.dfdx;
  dfdx.setZero(STATE_DIM, STATE_DIM);
  dfdx(0, 2) = std::cos(x(3));
  dfdx(0, 3) = -x(2) * std::sin(x(3));
  dfdx(1, 2) = std::sin(x(3));
  dfdx(1, 3) = x(2) * std::cos(x(3));

  ocs2::matrix_t &dfdu = dynamics.dfdu;
  dfdu.setZero(STATE_DIM, INPUT_DIM);
  dfdu(2, 0) = 1.0;
  dfdu(3, 1) = 1.0;

  return dynamics;
}
