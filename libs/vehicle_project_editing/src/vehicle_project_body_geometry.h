#pragma once

#include <string>

#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project_editing::internal {

void AddDefaultCube(vehicle_project::VehicleProject& project, const std::string& body_name);

// Returns whether any surviving body received a replacement cube.
bool RestoreDefaultCubes(const std::optional<vehicle_project::VisualDefinition>& before,
                         vehicle_project::VehicleProject& edited);

}  // namespace orvd::vehicle_project_editing::internal
