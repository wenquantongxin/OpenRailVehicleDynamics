#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"

#include <utility>

namespace orvd::vehicle_project {

VehicleProject MakeVehicleProject(configuration::VehicleDefinition vehicle_definition) {
    return {.vehicle_definition = std::move(vehicle_definition)};
}

}  // namespace orvd::vehicle_project
