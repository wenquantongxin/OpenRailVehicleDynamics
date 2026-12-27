#pragma once

#include <cstddef>
#include <filesystem>
#include <span>
#include <string>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/configuration/simulation_sample_clock.h"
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

// A run that constraints stopped is archived as a shorter one, which ends at the last output
// sample it reached: the clock and the stated duration are set to that. `output_count` counts the
// samples reached, the initial state included. Throws std::runtime_error with the reason of the
// stop when there is no other.
void ShortenRunAtConstraintStop(configuration::SimulationSampleClock& clock,
                                vehicle_simulation::PassiveSimulationInputs& inputs,
                                std::size_t output_count, const std::string& reason);

// Observes every placed body that is no contact carrier on the track, and the
// bodies of blocks in world coordinates in the world. The system has wheel-rail
// contact and outlives the plan.
[[nodiscard]] vehicle_simulation::PassiveContactObservationPlan ProjectContactObservations(
    const configuration::AssembledVehicleSystem& assembled,
    std::span<const configuration::ResolvedBodyPlacement> body_placements,
    const configuration::MechanicalAssemblyInput& assembly);

}  // namespace orvd::simulate_project
