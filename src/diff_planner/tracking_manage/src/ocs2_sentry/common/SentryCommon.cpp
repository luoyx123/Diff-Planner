#include "tracking_manage/ocs2_sentry/common/SentryCommon.h"

size_t state_dim = 5;
size_t input_dim = 2;
size_t constraint_dim = 8;

SentryCommon::SentryCommon() {
  velocity = Eigen::VectorXd::Zero(4);
  force = Eigen::VectorXd::Zero(4);
  dynamics = Eigen::VectorXd::Zero(3);
  kinetic = Eigen::VectorXd::Zero(3);
  torque = Eigen::VectorXd::Zero(4);
  acceleration = Eigen::VectorXd::Zero(4);
  I = Eigen::VectorXd::Zero(4);
}
