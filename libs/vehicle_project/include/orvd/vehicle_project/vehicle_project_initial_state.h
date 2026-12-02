#pragma once

#include "orvd/configuration/initial_positions.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Imports the resolved state into a project with a line, matching mechanical and contact bindings.
void ImportInitialState(VehicleProject& project, const configuration::ResolvedStartupState& state);

// The position part consumed by the multibody kinematics.
[[nodiscard]] configuration::InitialPositions ExtractInitialPositions(
    const ProjectInitialState& state);

}  // namespace orvd::vehicle_project
