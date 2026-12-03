#pragma once

#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// A wheel-rail start-up needs a line on which to place its carriers and rails.
void RequireTrackForContactStartup(const VehicleProject& project);

// Imports the resolved state with its rail datum. Vehicle, wheel and contact strategy must match.
void ImportInitialState(VehicleProject& project, const configuration::ResolvedStartupState& state);

}  // namespace orvd::vehicle_project
