#include "vehicle_definition_invariants.h"

#include <stdexcept>
#include <string>
#include <unordered_set>

namespace orvd::configuration::internal {

void RequireVehicleMechanicalTrackStationLayoutInvariants(
    const VehicleDefinition& vehicle, const std::string& origin) {
    const auto& layout = vehicle.mechanical_track_station_layout;
    const std::string path = origin + ".mechanical_track_station_layout";

    std::unordered_set<std::string> free_body_names;
    for (const VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
        if (body.moves_freely_in_world) {
            free_body_names.insert(body.name);
        }
    }

    std::unordered_set<std::string> station_reference_names;
    for (const std::string& name :
         layout.wheel_pair_station_reference_body_names) {
        if (name.empty()) {
            throw std::invalid_argument(
                path +
                ".wheel_pair_station_reference_body_names contains an empty "
                "name");
        }
        if (!free_body_names.contains(name)) {
            throw std::invalid_argument(path + ".wheel_pair_station_reference_body_names names '" +
                                        name +
                                        "', which is not a free body in the mechanical definition");
        }
        if (!station_reference_names.insert(name).second) {
            throw std::invalid_argument(path +
                                        ".wheel_pair_station_reference_body_names "
                                        "repeats '" +
                                        name + "'");
        }
    }
}

}  // namespace orvd::configuration::internal
