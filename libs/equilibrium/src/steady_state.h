#pragma once

#include "rolling_motion.h"
#include "vehicle_at_rest.h"

namespace orvd::equilibrium::internal {

// Lets the vehicle settle from its stated pose and returns its input in the state
// it settles in, with the wheel loads found there. It runs in one rolling motion, all
// of whose speeds change in the same proportion, if at all.
//
// Every generalized force balances within 1e-8 of the total weight, with moments
// taken over 1 m, and no internal force changes by more per metre run. Throws
// std::runtime_error when there is no such state, naming what stays furthest from
// it, and when a wheel carries nothing in it.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveSteadyState(VehicleAtRest vehicle,
                                                                      const RollingMotion& motion);

}  // namespace orvd::equilibrium::internal
