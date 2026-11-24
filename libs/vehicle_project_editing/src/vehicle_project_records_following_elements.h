#pragma once

#include <algorithm>
#include <string>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project_editing::internal {

// Visits the mechanical record and the initial coordinate record it owns, if present.
template <typename Kind, typename Project, typename Record, typename Visit>
void VisitPropertyRecords(Project& project, Record& record, Visit visit) {
    visit(record);
    if constexpr (vehicle_project::KindWithInitialPosition<Kind>) {
        if (Kind::HasIndependentInitialPosition(record)) {
            auto& poses = project.initial_state.positions.*Kind::kInitialPositions;
            const auto found =
                std::ranges::find(poses, record.*Kind::kElementName, Kind::kInitialName);
            if (found != poses.end()) {
                visit(*found);
            }
        }
    }
}

// Renames `element` to `new_name` in the records that follow it.
void RenameRecordsFollowingElement(vehicle_project::VehicleProject& project,
                                   const vehicle_project::ElementReference& element,
                                   const std::string& new_name);

// Removes the records that follow `element`. Groups stay, emptied or not.
void RemoveRecordsFollowingElement(vehicle_project::VehicleProject& project,
                                   const vehicle_project::ElementReference& element);

void RemoveFreeBodyInitialPose(vehicle_project::VehicleProject& project,
                               const std::string& body_name);

}  // namespace orvd::vehicle_project_editing::internal
