#pragma once

#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// A new project containing the supplied mechanical definition.
[[nodiscard]] VehicleProject MakeVehicleProject(
    configuration::VehicleDefinition vehicle_definition);

}  // namespace orvd::vehicle_project
