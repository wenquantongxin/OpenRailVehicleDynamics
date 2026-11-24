#pragma once

#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Imports the named free-body and joint positions after matching the vehicle binding.
void ImportInitialPositions(VehicleProject& project,
                            const configuration::ResolvedStartupState& state);

}  // namespace orvd::vehicle_project
