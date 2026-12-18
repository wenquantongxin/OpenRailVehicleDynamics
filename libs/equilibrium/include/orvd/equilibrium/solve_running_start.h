#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds the state in which a vehicle starts to run at a stated speed, beginning from the state
// the input states: a rail vehicle along straight track, or a vehicle on tyres on a road.
//
// On rails it is the start SIMPACK gives a solver, and nothing moves the vehicle. In the state
// as stated, with its velocities, the rail of every wheel-rail interface is shifted so that its
// wheel carries its target load (configuration::CalibrateNominalRailOffsets). Then the free
// bodies placed on the track run along it at the speed, and every axle turns at the speed over
// the effective rolling radius of its contact
// (forces::WheelRailContactForcePlan::CalcEffectiveRollingRadii): of the wheels that turn one
// axle, that of the one declared last, as SIMPACK's Vehicle Globals set it. All else keeps
// turning relative to the track as the input states, as far as its joints allow: what is welded
// to a wheel is carried along. The rate of a joint is relative: that of an axle box changes with
// its wheelset, and a box that did not turn still does not. Positions, nominal forces and target
// loads stay as stated, and nothing is balanced: what is out of balance moves once the run
// begins. Track irregularities take part as the input states them.
//
// On a road, which is level, all free bodies run, and the speed is that of the origin of the
// first one in the horizontal direction of its x axis. The road guides nothing. Found as well
// are therefore the velocity at which the vehicle drifts to the side as a whole and the rate at
// which it turns about the vertical, whatever the input states of them. Both are zero for a
// symmetric vehicle in a symmetric pose. Nothing drives or steers the vehicle: the rolling
// resistance of tyres changes the velocities that its speed gives in one common proportion, and
// no others. With these accelerations, and those of its turn, every
// generalized force balances within 1e-8 of the total weight, moments taken over 1 m. The pose
// is found together with the velocities.
//
// A series spring-damper and a tyre to the side have a force of their own, which follows the
// motion with a delay. It is the one that they settle at in this motion.
//
// All this describes the start. Where the track changes further on, a wheel is out of
// balance, or the velocities deform a spring, the run may not stay like this.
//
// The track has the same direction, grade and superelevation wherever a body of the vehicle
// stands. Stated series forces and lateral tyre forces are not read. Nominal forces are: every
// translational spring-damper and point-to-point hysteretic spring needs one, and nothing else
// may have one.
//
// Returns the input in that state, ready to start from: on rails with the velocities of its
// bodies and joints and its series forces, on a road with its positions as well and its lateral
// tyre forces.
//
// There may be other such states on a road than the one reached from the stated pose, and this
// one need not be stable. Wheels that turn independently do not centre themselves.
//
// Throws std::invalid_argument for a speed that is not positive, for a vehicle on changing
// track or without wheels on rails or tyres, for a rail vehicle whose target loads are not one
// positive pair for every carrier, for a tyre that does not press on the road in the stated
// pose, and when the input cannot be assembled or does not state every position and nominal
// force once. Throws std::runtime_error when a target load cannot be carried within the rail
// offsets SIMPACK admits. Throws SolutionNotFound (solution_not_found.h) when no state is found
// on a road, naming what stays furthest from it.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second);

}  // namespace orvd::equilibrium
