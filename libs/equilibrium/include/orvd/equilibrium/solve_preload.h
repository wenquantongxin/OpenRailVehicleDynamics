#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::equilibrium {

// How a rigid body starts to move when it is released from rest.
struct RemainingAcceleration {
    std::string body_name;
    Eigen::Vector3d of_mass_center_in_world_meters_per_second_squared;
    Eigen::Vector3d angular_in_world_radians_per_second_squared;
};

struct PreloadSolution {
    // With the nominal forces found, and the wheel supports as target support forces.
    configuration::MechanicalAssemblyInput input;

    // Of every rigid body, by its address, in declaration order, under these forces. All
    // are zero, but for rounding, when they hold the vehicle where it stands.
    std::vector<RemainingAcceleration> remaining_accelerations;
};

// Finds the nominal forces and wheel supports that hold a vehicle at rest in the
// pose the input states, or come closest to it.
//
// The unknowns are the nominal force of each translational spring-damper along
// the axes it is stiff in and the input does not mark in
// `components_kept_by_preload`, that of each stiff point-to-point hysteretic
// spring without the mark `kept_by_preload`, and one support per wheel-rail
// interface: a force on the wheel along -z_T through the origin of its profile on
// the axle. The contact itself is not evaluated. The unknowns are found from zero.
//
// Every translational spring-damper and point-to-point hysteretic spring needs a
// stated nominal force, if only of zero, and nothing else may have one. What is marked
// or has no stiffness stays as stated and acts as a given force. Stated series forces,
// wheel loads and rates, and the rail offset, have no influence.
//
// The unknown forces are those that ideal rigid constraints in their place would
// exert: they minimize r^T M^-1 r, with the generalized force r left over and the
// generalized mass matrix M. Among equal solutions the sum of squared unknown forces
// is the smallest.
//
// Throws std::invalid_argument when the input cannot be assembled, does not state every
// position and nominal force once, or carries a tyre, whose law needs a speed. Throws
// SolutionNotFound (solution_not_found.h) when a wheel has no compressive support; up
// to 1e-12 of the total weight counts as none. With redundant supports another
// solution may still have one.
[[nodiscard]] PreloadSolution SolvePreload(configuration::MechanicalAssemblyInput input);

}  // namespace orvd::equilibrium
