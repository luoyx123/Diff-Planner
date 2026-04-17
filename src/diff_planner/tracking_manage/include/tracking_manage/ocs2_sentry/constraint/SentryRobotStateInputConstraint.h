#pragma once

#include <ocs2_core/Types.h>
#include <ocs2_core/constraint/StateInputConstraint.h>

#include "tracking_manage/ocs2_sentry/common/SentryCommon.h"

class SentryStateInputConstraint final : public ocs2::StateInputConstraint
{
public:
  SentryStateInputConstraint();
  ~SentryStateInputConstraint() override = default;

  SentryStateInputConstraint *clone() const override { return new SentryStateInputConstraint(*this); }

  size_t getNumConstraints(ocs2::scalar_t) const override { return 8; }

  ocs2::vector_t getValue(ocs2::scalar_t time,
                          const ocs2::vector_t &state,
                          const ocs2::vector_t &input,
                          const ocs2::PreComputation &preComp) const override;

  ocs2::VectorFunctionLinearApproximation getLinearApproximation(
      ocs2::scalar_t time,
      const ocs2::vector_t &state,
      const ocs2::vector_t &input,
      const ocs2::PreComputation &preComp) const override;

private:
  ocs2::scalar_t max_input_acceleration_ = 10.0;
  ocs2::scalar_t max_input_angular_ = 2.0;
  ocs2::scalar_t max_state_velocity_ = 5.0;
  ocs2::scalar_t max_input_angacc_ = 2000.0;
};
