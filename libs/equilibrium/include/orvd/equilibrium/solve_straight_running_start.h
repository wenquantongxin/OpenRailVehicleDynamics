#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds the state in which a rail vehicle starts to run freely along straight
// track at a stated speed, beginning from the pose the input states.
//
// In that state all bodies run along the track alike while every wheel turns about
// its axle. Nothing drives the vehicle: a grade, or the creep resistance of an
// uneven load, changes all its speeds in one common proportion. With these
// accelerations every generalized force balances within 1e-8 of the total weight,
// moments taken over 1 m, and no series force changes by more per metre run.
//
// All this describes the start. Where the track changes further on, or a wheel is
// out of balance, the run does not stay like this.
//
// The track has the same direction, grade and superelevation wherever a body of
// the vehicle stands. The rail offset and the track irregularities are left out.
// Stated rates, series forces and wheel loads are not read; nominal forces are, as
// in SolveStaticEquilibrium.
//
// Returns the input in that state, ready to start from: with its positions, the
// speeds of its bodies and joints, the wheel loads found there, zero series
// forces and a zero rail offset. Irregularities stay as stated.
//
// There may be other such states than the one reached from the stated pose, and
// this one need not be stable. Wheels that turn independently do not centre
// themselves.
//
// Throws std::invalid_argument for a speed that is not positive, for a vehicle on
// changing track, without wheels on rails or with one that cannot turn by itself,
// and where SolveStaticEquilibrium does. Throws
// std::runtime_error when no such state is found, and when a wheel carries
// nothing in it.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveStraightRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second);

}  // namespace orvd::equilibrium
