#pragma once

#include <string>
#include <vector>

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::equilibrium {

// An equation of motion left out of balance: the generalized force still
// missing along one velocity component of a free body or joint, positive in the
// direction of that velocity. N for a translation and N m for a rotation.
struct GeneralizedForceImbalance {
    std::string owner_name;
    multibody_model::MechanicalCoordinateKind coordinate_kind;
    int velocity_component;
    double missing_generalized_force;
};

// All names are object addresses of the input.
struct PreloadSolution {
    // One record for every translational spring-damper and point-to-point
    // hysteretic spring, with the marks of the input, and every contact carrier,
    // in declaration order. They hold the vehicle only if nothing is left out of
    // balance.
    std::vector<configuration::TranslationalSpringDamperNominalForce> nominal_forces;
    std::vector<configuration::PointToPointHystereticSpringNominalForce> axial_nominal_forces;
    std::vector<configuration::WheelPairTargetSupportForces> support_forces;

    int unknown_count{};
    int rank{};

    // The imbalances above 1e-9 of the total weight, with moments taken over
    // 1 m. Empty when the vehicle is balanced where it stands.
    std::vector<GeneralizedForceImbalance> imbalances;
};

// Finds the nominal forces and wheel supports that hold a vehicle at rest in the
// pose the input states.
//
// The unknowns are the nominal force of each translational spring-damper along
// the axes it is stiff in and the input does not mark in
// `components_kept_by_preload`, that of each stiff point-to-point hysteretic
// spring without the mark `kept_by_preload`, and one support per wheel-rail
// interface: a force on the wheel along -z_T through the origin of its profile on
// the axle. The contact itself is not evaluated. What is marked stays as stated,
// stiff or not, and the unknowns are found from zero. All other stated forces,
// loads and rates, and the rail offset, have no influence.
//
// The solution has the smallest sum of squared imbalances, with moments taken
// over 1 m, and among equal ones the smallest sum of squared unknown forces.
//
// Throws std::invalid_argument when the input cannot be assembled, does not
// state every position once, or carries a tyre, whose law needs a speed. Throws
// SolutionNotFound (solution_not_found.h) when the vehicle is balanced, but with a
// wheel that has no compressive support; up to 1e-12 of the total weight counts as
// none. With redundant supports another solution may still have one.
[[nodiscard]] PreloadSolution SolvePreload(const configuration::MechanicalAssemblyInput& input);

}  // namespace orvd::equilibrium
