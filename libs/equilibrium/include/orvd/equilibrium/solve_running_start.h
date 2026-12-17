#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds the state in which a vehicle starts to run freely at a stated speed, beginning from
// the pose the input states: a rail vehicle along straight track, or a vehicle on tyres on a
// road.
//
// The speed gives two kinds of velocity. The free bodies placed on the track run along
// it, and the wheels in contact with the rails turn so that they roll. All else keeps
// turning relative to the track as the input states, as far as its joints allow: what
// is welded to a wheel is carried along. The rate of a joint is relative: that of an
// axle box changes with its wheelset, and a box that did not turn still does not.
//
// On a road, which is level, all free bodies run, and the speed is that of the origin of the
// first one in the horizontal direction of its x axis. The road guides nothing. Found as well
// are therefore the velocity at which the vehicle drifts to the side as a whole and the rate at
// which it turns about the vertical, whatever the input states of them. Both are zero for a
// symmetric vehicle in a symmetric pose.
//
// A series spring-damper and a tyre to the side have a force of their own, which follows the
// motion with a delay. It is the one that they settle at in this motion.
//
// Nothing drives or steers the vehicle: a grade, the rolling resistance of tyres, or the creep
// resistance of an uneven load changes the velocities that its speed gives in one common
// proportion, and no others. With these accelerations, and those of its turn, every
// generalized force balances within 1e-8 of the total weight, moments taken over 1 m.
//
// All this describes the start. Where the track changes further on, a wheel is out of
// balance, or the velocities deform a spring, the run may not stay like this.
//
// The track has the same direction, grade and superelevation wherever a body of
// the vehicle stands. The rail offset and the track irregularities are left out.
// Stated series forces, lateral tyre forces and wheel loads are not read. Nominal forces are:
// every translational spring-damper and point-to-point hysteretic spring needs one, and
// nothing else may have one.
//
// Returns the input in that state, ready to start from: with its positions, the
// speeds of its bodies and joints, the wheel loads, series forces and lateral tyre forces found
// there and a zero rail offset. Irregularities stay as stated.
//
// There may be other such states than the one reached from the stated pose, and
// this one need not be stable. Wheels that turn independently do not centre
// themselves.
//
// Throws std::invalid_argument for a speed that is not positive, for a vehicle on
// changing track or without wheels on rails or tyres, for a tyre that does not press on the
// road in the stated pose, and when the input cannot be assembled or does not state every
// position and nominal force once. Throws SolutionNotFound (solution_not_found.h) when no such
// state is found, naming what stays furthest from it, and when a wheel on a rail carries
// nothing in it; up to 1e-12 of the total weight counts as nothing.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second);

}  // namespace orvd::equilibrium
