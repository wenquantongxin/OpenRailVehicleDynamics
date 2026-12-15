#pragma once

#include <memory>
#include <vector>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/mechanical_assembly_input.h"

namespace orvd::configuration {

// The initial context borrows its system. Only track-referenced bodies have station metadata.
struct AssembledMechanicalSystem {
    std::unique_ptr<AssembledVehicleSystem> vehicle_system;
    std::unique_ptr<system_assembly::SystemRuntimeContext> initial_context;
    std::vector<ResolvedBodyPlacement> body_placements;
    std::vector<ResolvedWheelPairPlacement> wheel_pair_placements;
};

// Checks the mechanical and contact declarations without placing bodies or loading contact assets.
[[nodiscard]] std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalDeclaration(
    const MechanicalAssemblyInput& input);

// Assembles everything the input declares, its wheel-rail contact included, but
// places nothing. The contact needs the track, the contact settings and the
// stations of its carriers; rates, nominal forces and wheel loads are not read.
[[nodiscard]] std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalModel(
    const MechanicalAssemblyInput& input);

// Places the specified initial coordinates in the world and appends track body stations.
// A draft can be placed before it supplies all the values needed for a runtime context.
[[nodiscard]] MechanicalInitialState PlaceMechanicalInitialState(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line,
    std::vector<ResolvedBodyPlacement>& body_placements);

// Every translational spring-damper needs one nominal force, by its address, and
// nothing else may have one.
void RequireNominalForces(const MechanicalAssemblyInput& input);

// The complete model in its initial state, ready to run. Contact carriers have
// to move forward, and every nominal force and wheel load has to be stated.
[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input);

}  // namespace orvd::configuration
