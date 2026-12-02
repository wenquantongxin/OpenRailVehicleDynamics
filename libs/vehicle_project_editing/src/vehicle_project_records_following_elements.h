#pragma once

#include <string>

#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project_editing::internal {

// Renames `element` to `new_name` in the records that follow it.
void RenameRecordsFollowingElement(vehicle_project::VehicleProject& project,
                                   const vehicle_project::ElementReference& element,
                                   const std::string& new_name);

// Removes the records that follow `element`. Groups stay, emptied or not.
void RemoveRecordsFollowingElement(vehicle_project::VehicleProject& project,
                                   const vehicle_project::ElementReference& element);

void RemoveFreeBodyInitialState(vehicle_project::VehicleProject& project,
                                const std::string& body_name);

}  // namespace orvd::vehicle_project_editing::internal
