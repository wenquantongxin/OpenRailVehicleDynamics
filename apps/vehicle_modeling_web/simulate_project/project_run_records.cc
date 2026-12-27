#include "project_run_records.h"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <variant>
#include <vector>

namespace orvd::simulate_project {

vehicle_simulation::PassiveSimulationInputs ProjectRunInputs(
    const vehicle_project::VehicleProject& project,
    const configuration::MechanicalAssemblyInput& assembly,
    const std::filesystem::path& project_file, const std::filesystem::path& data_root) {
    const auto& vehicle = project.vehicle_definition;
    vehicle_simulation::PassiveSimulationInputs inputs{
        project_file, data_root, vehicle.vehicle_name,
        vehicle.mechanical_definition_identifier,
        project.initial_state.load_condition_identifier,
        *project.gravitational_acceleration_meters_per_second_squared, project.simulation,
        std::nullopt, std::nullopt};
    if (project.track) {
        auto& track = inputs.track.emplace();
        for (const auto& block : assembly.blocks) {
            for (const auto& state : block.free_bodies) {
                if (const auto* body = std::get_if<configuration::FreeBodyStartupState>(&state))
                    track.longitudinal_velocities_meters_per_second.emplace(
                        configuration::SolverObjectName(body->body_name),
                        body->body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second.x());
            }
        }
        const auto& source = project.track->irregularity;
        if (const auto* library = std::get_if<vehicle_project::LibraryIrregularity>(&source))
            track.external_irregularity = library->identifier;
        else if (const auto* imported = std::get_if<vehicle_project::ImportedIrregularity>(&source))
            track.external_irregularity = project_file.parent_path() / imported->manifest_path;
    }
    if (const auto& contact = assembly.contact)
        inputs.wheel_rail.emplace(contact->wheel.profile.identifier(), contact->rail_profile_identifier,
                                  contact->computation.contact_strategy_identifier);
    return inputs;
}

void ShortenRunAtConstraintStop(configuration::SimulationSampleClock& clock,
                                vehicle_simulation::PassiveSimulationInputs& inputs,
                                std::size_t output_count, const std::string& reason) {
    if (output_count < 2) throw std::runtime_error(reason);
    auto& settings = inputs.settings;
    settings.duration_nanoseconds =
        static_cast<std::int64_t>(clock.TargetTimeNanoseconds(output_count - 1));
    clock = configuration::SimulationSampleClock(settings.duration_nanoseconds,
                                                 settings.sample_period_nanoseconds);
}

vehicle_simulation::PassiveContactObservationPlan ProjectContactObservations(
    const configuration::AssembledVehicleSystem& assembled,
    std::span<const configuration::ResolvedBodyPlacement> body_placements,
    const configuration::MechanicalAssemblyInput& assembly) {
    const auto& contact = *assembled.wheel_rail_contact_force_plan();
    std::unordered_set<std::string_view> carrier_bodies;
    for (int carrier = 0; carrier < contact.carrier_count(); ++carrier)
        carrier_bodies.insert(contact.carrier_definition(carrier).body_name);
    std::vector<std::string> track_bodies, world_bodies;
    for (const auto& placement : body_placements) {
        if (!carrier_bodies.contains(placement.body_name))
            track_bodies.push_back(placement.body_name);
    }
    for (const auto& block : assembly.blocks) {
        if (block.uses_track_coordinates)
            continue;
        for (const auto& body : block.mechanics.rigid_bodies)
            world_bodies.push_back(configuration::SolverObjectName(body.name));
    }
    return {assembled, body_placements, track_bodies, world_bodies};
}

}  // namespace orvd::simulate_project
