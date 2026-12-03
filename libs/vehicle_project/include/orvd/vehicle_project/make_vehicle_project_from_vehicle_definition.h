#pragma once

#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Creates a project with free bodies at the origin and joints at their mechanical defaults.
[[nodiscard]] VehicleProject MakeVehicleProject(
    configuration::VehicleDefinition vehicle_definition,
    configuration::SimulationSettings simulation,
    std::optional<configuration::VehicleContactRecord> contact_record = std::nullopt);

}  // namespace orvd::vehicle_project
