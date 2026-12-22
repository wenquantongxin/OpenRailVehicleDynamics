#pragma once

#include <filesystem>
#include <span>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"

// What the archive of a project's run records beside its results, and how its
// wheel-rail contact is observed. Shared by the entries that run a project.

namespace orvd::simulate_project {

// The project and the input its system was assembled from, as the archive
// names them. The wheel-rail entry is that of the default contact solver.
[[nodiscard]] vehicle_simulation::PassiveSimulationInputs ProjectRunInputs(
    const vehicle_project::VehicleProject& project,
    const configuration::MechanicalAssemblyInput& assembly,
    const std::filesystem::path& project_file, const std::filesystem::path& data_root);

// Observes every placed body that is no contact carrier on the track, and the
// bodies of blocks in world coordinates in the world. The system has wheel-rail
// contact and outlives the plan.
[[nodiscard]] vehicle_simulation::PassiveContactObservationPlan ProjectContactObservations(
    const configuration::AssembledVehicleSystem& assembled,
    std::span<const configuration::ResolvedBodyPlacement> body_placements,
    const configuration::MechanicalAssemblyInput& assembly);

}  // namespace orvd::simulate_project
