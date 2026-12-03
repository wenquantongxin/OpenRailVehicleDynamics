#pragma once

#include "orvd/track_geometry/track_geometry_validation_error.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "vehicle_project_sequence_operations.h"

namespace orvd::vehicle_project_editing::internal {

void RegisterTrackProfileSequences(SequenceRegistry& registry);
void AppendTrackProfiles(const configuration::TrackGeometryRecord& geometry,
                         std::vector<ModelTreeNode>& nodes);
[[nodiscard]] MechanicalCheckMessage LocateTrackGeometryRefusal(
    const configuration::TrackGeometryRecord& geometry,
    const track_geometry::TrackGeometryValidationError& error);

}  // namespace orvd::vehicle_project_editing::internal
