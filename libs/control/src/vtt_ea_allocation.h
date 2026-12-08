#pragma once

#include <Eigen/Core>

#include "orvd/control/vtt_ea_mpc.h"

namespace orvd::control::internal {

struct EaSectionVelocity {
    double forward;
    double left;
    double yaw_rate;
};

Eigen::Vector2d MeasuredSectionWrench(const VttEaMpcParameters& parameters,
                                     const VttEaObservation& observation, std::size_t section);
void AllocateEaWheels(const VttEaMpcParameters& parameters, const VttEaObservation& observation,
                      std::size_t section, const EaSectionVelocity& velocity, const Eigen::Vector3d& demand,
                      VttControlCommand& command);

}  // namespace orvd::control::internal
