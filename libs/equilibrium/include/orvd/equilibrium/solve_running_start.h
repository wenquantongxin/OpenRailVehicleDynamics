#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds the state in which a rail vehicle starts to run freely along straight
// track at a stated speed, beginning from the pose the input states.
//
// The speed gives two kinds of velocity. The free bodies placed on the track run along
// it, and the wheels in contact with the rails turn so that they roll. All else keeps
// turning relative to the track as the input states, as far as its joints allow: what
// is welded to a wheel is carried along. The rate of a joint is relative: that of an
// axle box changes with its wheelset, and a box that did not turn still does not.
//
// A series spring-damper has a force of its own, which follows the motion with a delay. It is
// the one that it settles at in this motion.
//
// Nothing drives the vehicle: a grade, or the creep resistance of an uneven load,
// changes the velocities that its speed gives in one common proportion, and no others.
// With these accelerations every generalized force balances within 1e-8 of the total
// weight, moments taken over 1 m.
//
// All this describes the start. Where the track changes further on, a wheel is out of
// balance, or the velocities deform a spring, the run may not stay like this.
//
// The track has the same direction, grade and superelevation wherever a body of
// the vehicle stands. The rail offset and the track irregularities are left out.
// Stated series forces and wheel loads are not read. Nominal forces are: every
// translational spring-damper and point-to-point hysteretic spring needs one, and
// nothing else may have one.
//
// Returns the input in that state, ready to start from: with its positions, the
// speeds of its bodies and joints, the wheel loads and series forces found there and a
// zero rail offset. Irregularities stay as stated.
//
// There may be other such states than the one reached from the stated pose, and
// this one need not be stable. Wheels that turn independently do not centre
// themselves.
//
// Throws std::invalid_argument for a speed that is not positive, for a vehicle on
// changing track or without wheels on rails, and when the input cannot be assembled,
// does not state every position and nominal force once, or carries a tyre. Throws
// SolutionNotFound (solution_not_found.h) when no such state is found, naming what stays
// furthest from it, and when a wheel carries nothing in it; up to 1e-12 of the total
// weight counts as nothing.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second);

}  // namespace orvd::equilibrium
