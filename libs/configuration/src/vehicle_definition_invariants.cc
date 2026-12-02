#include "vehicle_definition_invariants.h"

#include <cstddef>
#include <string>
#include <unordered_set>

#include "record_validation_error.h"

namespace orvd::configuration::internal {

void RequireVehicleMechanicalTrackStationLayoutInvariants(
    const VehicleDefinition& vehicle, const std::string& origin) {
    const auto& reference_bodies =
        vehicle.mechanical_track_station_layout.wheel_pair_station_reference_body_names;
    const std::string path =
        origin + ".mechanical_track_station_layout.wheel_pair_station_reference_body_names";

    std::unordered_set<std::string> free_body_names;
    for (const VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
        if (body.moves_freely_in_world) {
            free_body_names.insert(body.name);
        }
    }

    std::unordered_set<std::string> station_reference_names;
    for (std::size_t index = 0; index < reference_bodies.size(); ++index) {
        const auto& name = reference_bodies[index];
        if (name.empty()) {
            throw StationReferenceError(index, path + " contains an empty name");
        }
        if (!free_body_names.contains(name)) {
            throw StationReferenceError(
                index, path + " names '" + name +
                           "', which is not a free body in the mechanical definition");
        }
        if (!station_reference_names.insert(name).second) {
            throw StationReferenceError(index, path + " repeats '" + name + "'");
        }
    }
}

}  // namespace orvd::configuration::internal
