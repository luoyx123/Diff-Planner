#ifndef TRACKING_MANAGE_SENTRY_COMMON_H_
#define TRACKING_MANAGE_SENTRY_COMMON_H_

#include <ocs2_core/Types.h>

#include <cstddef>

extern size_t state_dim;
extern size_t input_dim;
extern size_t constraint_dim;

class SentryCommon {
public:
  SentryCommon();

  ocs2::vector_t velocity;
  ocs2::vector_t force;
  ocs2::vector_t kinetic;
  ocs2::vector_t dynamics;
  ocs2::vector_t torque;
  ocs2::vector_t acceleration;
  ocs2::vector_t I;
};

#endif
