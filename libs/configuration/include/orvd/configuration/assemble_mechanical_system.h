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

[[nodiscard]] AssembledMechanicalSystem AssembleMechanicalSystem(
    const MechanicalAssemblyInput& input, const std::filesystem::path& data_root);

}  // namespace orvd::configuration
