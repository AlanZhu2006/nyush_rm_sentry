#ifndef SENTRY_CONTROL_CONTROL_INPUTS_HPP
#define SENTRY_CONTROL_CONTROL_INPUTS_HPP

#include "sentry_control/omni_mpc_core.hpp"

#include <string>

namespace sentry_control
{
struct ObstacleSnapshot
{
  std::string frame;
  double stamp_s{};
  std::vector<DynamicObstacle> obstacles;
};

/// Parse the shared JSON topics. Malformed inputs throw std::exception.
SpinProfile parseSpin(const std::string & data);
ObstacleSnapshot parseObstacles(const std::string & data);
}  // namespace sentry_control

#endif
