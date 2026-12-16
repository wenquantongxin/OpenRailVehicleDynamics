#include "vehicle_at_rest.h"

#include <vector>

namespace orvd::equilibrium {

using configuration::MechanicalAssemblyInput;

double internal::TotalWeight(const MechanicalAssemblyInput& input) {
    double mass = 0.0;
    for (const auto& block : input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies) mass += body.mass_kilograms;
    return mass * input.gravitational_acceleration_meters_per_second_squared;
}

internal::VehicleAtRest::VehicleAtRest(const MechanicalAssemblyInput& stated)
    : input(stated), total_weight(TotalWeight(stated)) {
    configuration::RequireNominalForces(stated);
    if (input.contact) input.contact->rail_profile_reference_vertical_offset_meters = 0.0;
    auto on_smooth_track = input;
    if (on_smooth_track.track) on_smooth_track.track->irregularity = nullptr;
    assembled = configuration::AssembleMechanicalModel(on_smooth_track);
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    std::vector<configuration::ResolvedBodyPlacement> placements;
    const auto placed =
        configuration::PlaceMechanicalInitialState(input, line ? &*line : nullptr, placements);
    context = placed.MakeRuntimeContextAtRest(*assembled);
    stated_velocities = placed.GeneralizedVelocities(assembled->model());
}

}  // namespace orvd::equilibrium
