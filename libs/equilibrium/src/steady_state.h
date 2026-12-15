#pragma once

#include <Eigen/Core>

#include "rolling_motion.h"
#include "vehicle_at_rest.h"

namespace orvd::equilibrium::internal {

// A vehicle in one rolling motion, all of whose speeds change in the same
// proportion, if at all.
struct SteadyState {
    Eigen::VectorXd positions;
    Eigen::VectorXd wheel_speeds;
    double relative_speed_change_per_second{};
    Eigen::VectorXd missing_force{};       // the generalized force still missing
    Eigen::VectorXd series_force_rates{};  // in N/s
};

// The state the vehicle settles in from its stated pose. Every generalized force
// balances within 1e-8 of the total weight, with moments taken over 1 m, and no
// series force changes by more per metre run. Throws std::runtime_error when there
// is none, naming what stays furthest from it.
[[nodiscard]] SteadyState Settle(VehicleOnTrack& vehicle, const RollingMotion& motion);

// Puts the vehicle into a state, writes its positions and wheel loads into the
// input to be returned and returns its generalized velocities. Refuses a wheel
// that carries nothing.
Eigen::VectorXd Adopt(const SteadyState& state, const RollingMotion& motion,
                      VehicleOnTrack& vehicle);

}  // namespace orvd::equilibrium::internal
