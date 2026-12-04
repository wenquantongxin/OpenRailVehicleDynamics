#pragma once

#include <filesystem>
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

// Places the specified initial coordinates in the world and appends track body stations.
// A draft can be placed before it supplies all the values needed for a runtime context.
[[nodiscard]] MechanicalInitialState PlaceMechanicalInitialState(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line,
    std::vector<ResolvedBodyPlacement>& body_placements);

[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input, const std::filesystem::path& data_root);

}  // namespace orvd::configuration
