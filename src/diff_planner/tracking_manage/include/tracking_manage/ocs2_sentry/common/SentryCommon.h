#ifndef TRACKING_MANAGE_SENTRY_COMMON_H_
#define TRACKING_MANAGE_SENTRY_COMMON_H_

#include <ocs2_core/Types.h>

#include <Eigen/Dense>
#include <cmath>
#include <cstddef>

extern size_t state_dim;
extern size_t input_dim;
extern size_t constraint_dim;

class SentryCommon {
public:
  SentryCommon();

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
  const double h = 0.056;
  double power_a = 0.0;
  double power_Ra = 0.0;
  double power_k = 0.0;
  double power_e = 0.0;
  double power_f1 = 0.0;
  double power_f2 = 0.0;
  ocs2::vector_t velocity;
  ocs2::vector_t force;
  ocs2::vector_t kinetic;
  ocs2::vector_t dynamics;
  ocs2::vector_t torque;
  ocs2::vector_t acceleration;
  ocs2::vector_t I;
  Eigen::Matrix<double, 3, 4> A;
  Eigen::Matrix<double, 4, 3> A_inv;
  Eigen::Matrix<double, 3, 3> R_inv;
  Eigen::Vector3d bias_force;
  Eigen::Matrix<double, 3, 3> C;
};

#endif
