#include "tracking_manage/ocs2_sentry/constraint/SentryRobotStateInputConstraint.h"

SentryStateInputConstraint::SentryStateInputConstraint()
    : StateInputConstraint(ocs2::ConstraintOrder::Linear)
{
}

ocs2::vector_t SentryStateInputConstraint::getValue(ocs2::scalar_t,
                                                    const ocs2::vector_t &state,
                                                    const ocs2::vector_t &input,
                                                    const ocs2::PreComputation &) const
{
  ocs2::vector_t constraint_value(constraint_dim);
  constraint_value << -input[0] + max_input_acceleration_,
      input[0] + max_input_acceleration_,
      -state[4] + max_input_angular_,
      state[4] + max_input_angular_,
      -state[2] + max_state_velocity_,
      state[2] + max_state_velocity_,
      -input[1] + max_input_angacc_,
      input[1] + max_input_angacc_;
  return constraint_value;
}

ocs2::VectorFunctionLinearApproximation SentryStateInputConstraint::getLinearApproximation(
    ocs2::scalar_t time,
    const ocs2::vector_t &state,
    const ocs2::vector_t &input,
    const ocs2::PreComputation &preComp) const
{
  ocs2::VectorFunctionLinearApproximation constraint;
  constraint.f = getValue(time, state, input, preComp);

  constraint.dfdx.setZero(constraint_dim, state_dim);
  constraint.dfdx(2, 4) = -1.0;
  constraint.dfdx(3, 4) = 1.0;
  constraint.dfdx(4, 2) = -1.0;
  constraint.dfdx(5, 2) = 1.0;

  constraint.dfdu.setZero(constraint_dim, input_dim);
  constraint.dfdu(0, 0) = -1.0;
  constraint.dfdu(1, 0) = 1.0;
  constraint.dfdu(6, 1) = -1.0;
  constraint.dfdu(7, 1) = 1.0;

  return constraint;
}
