#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// Finds the state in which a vehicle starts to run at a stated speed, beginning from the state
// the input states: a rail vehicle along straight track, or a vehicle on tyres on a road.
//
// On rails it is the start SIMPACK gives a solver, and nothing moves the vehicle. In the state
// as stated, with its velocities, the rail of every wheel-rail interface is shifted so that its
// wheel carries its target load (configuration::CalibrateNominalRailOffsets). Then the free
// bodies placed on the track run along it at the speed. Each independent wheel speed is
// the running speed divided by the effective rolling radius of the contact
// (forces::WheelRailContactForcePlan::CalcEffectiveRollingRadii). Of wheels that must turn
// together, the last interface declared sets the speed, as SIMPACK's Vehicle Globals do for
// one axle. Positions, nominal forces and target loads stay as stated. Nothing is balanced.
// What is out of balance moves once the run begins. Track irregularities take part as stated.
//
// On a road, which is level, all free bodies run, and the speed is that of the origin of the
// first one in the horizontal direction of its x axis. The road guides nothing. Found as well
// are therefore the velocity at which the vehicle drifts to the side as a whole and the rate at
// which it turns about the vertical, whatever the input states of them. Both are zero for a
// symmetric vehicle in a symmetric pose. Nothing drives or steers the vehicle: the rolling
// resistance of tyres changes the velocities that its speed gives in one common proportion, and
// no others. With these accelerations, and those of its turn, every
// generalized force balances within 1e-8 of the total weight, moments taken over 1 m. The pose
// is found together with the velocities. With constraints the search starts by closing
// the stated pose to within rounding and keeps each trial pose closed.
//
// On rails and on a road, rolling is sought with the constraints satisfied and
// elastic deformations unchanging. Damping allows steady relative motion. Starting
// from the rolling allowed by the joints, the solver keeps each wheel's motion
// and changes the other velocities as little as possible in the kinetic energy
// metric. Rates that have to follow the wheels are set by their speeds, whatever
// the input states. Independent motion stated in addition to rolling is kept. It is
// fitted as a whole while the wheels turn as they do: first to the constraints, then
// to unchanging elastic deformations. At the first fit that cannot be met, the motion
// found so far stays.
//
// Where rolling requires elastic deformation to change, only the constraints
// are imposed on that motion. Where even the constraints preclude rolling, the
// joints alone determine it. The road search may then find no balance. On assembly
// the usual checks apply to the returned state.
//
// A series spring-damper and a tyre to the side have a force of their own, which follows the
// motion with a delay. It is the one that they settle at in this motion.
//
// Such a motion need not exist for every mechanism. It describes only the start. Where
// the track changes further on, a wheel is out of balance, or the velocities deform a
// spring, the run may not stay like this.
//
// At the stations of track-referenced free bodies, the track frame must have one
// orientation and zero rotation per metre within rounding. Stated series and lateral
// tyre forces are ignored. Only translational spring-dampers and point-to-point
// hysteretic springs take nominal forces, one each.
//
// Returns the input in that state, on rails with the velocities of its
// bodies and joints and its series forces, on a road with its positions as well and its lateral
// tyre forces.
//
// There may be other such states on a road than the one reached from the stated pose, and this
// one need not be stable. Wheels that turn independently do not centre themselves.
//
// Throws std::invalid_argument for nonpositive speed, changing track, missing wheels,
// invalid positions or nominal forces, failure to give one positive load pair per
// carrier, or tyre law violations (including nonpositive normal force) even at trial
// states. Throws StartOffConstraints if the stated road pose needs more than rounding.
// Throws std::runtime_error if the allowed rail offsets cannot give a target load,
// or ConstraintFailure if a trial pose cannot close or the constraint response fails.
// Throws SolutionNotFound (solution_not_found.h) if the road search finds no balance
// or the number of independent wheel speeds changes.
[[nodiscard]] configuration::MechanicalAssemblyInput SolveRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second);

}  // namespace orvd::equilibrium
