#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds where a vehicle comes to rest under its own weight, starting from the
// pose the input states.
//
// Every generalized force balances within 1e-8 of the total weight, with moments
// taken over 1 m. The wheels stand on the rails as laid: the rail offset and the
// track irregularities are left out. Stated rates, series forces and wheel loads
// are not read. Nominal forces are, and every translational spring-damper and
// point-to-point hysteretic spring needs one, and nothing else may have one.
//
// Returns the input at rest in that pose, with the wheel loads found there as
// wheel-pair target support forces, zero series forces and a zero rail offset.
// Irregularities stay as stated. SolveStraightRunningStart gives a vehicle its
// speed.
//
// Whether the pose is the only one, or a stable one, is not examined.
//
// Throws std::invalid_argument when the input cannot be assembled, does not
// state every position and nominal force once, or carries a tyre, whose law
// needs a speed. Throws SolutionNotFound (solution_not_found.h) when no such pose is
// found, naming what stays furthest from balance, and when a wheel carries nothing in
// it; up to 1e-12 of the total weight counts as nothing.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveStaticEquilibrium(
    const configuration::MechanicalAssemblyInput& input);

}  // namespace orvd::equilibrium
