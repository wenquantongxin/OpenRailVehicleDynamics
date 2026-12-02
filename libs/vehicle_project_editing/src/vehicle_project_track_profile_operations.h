#pragma once

#include "orvd/track_geometry/track_geometry_validation_error.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"
#include "orvd/vehicle_project_editing/vehicle_project_track_profiles.h"

namespace orvd::vehicle_project_editing::internal {

void AppendTrackProfiles(const configuration::TrackGeometryRecord& geometry,
                         std::vector<ModelTreeNode>& nodes);
[[nodiscard]] std::vector<PropertyReading> ReadTrackRowProperties(
    const vehicle_project::VehicleProject& project, const SequenceSubject& subject);
[[nodiscard]] std::expected<const PropertyDescription*, std::string> DescribeTrackRowProperty(
    const SequenceSubject& subject, std::string_view name);
[[nodiscard]] std::expected<PropertySubject, SubjectEditRefusal> AssignTrackRowProperty(
    vehicle_project::VehicleProject& project, const SequenceSubject& subject, std::string_view name,
    const PropertyValue& value);
[[nodiscard]] std::expected<SequenceSubject, SubjectEditRefusal> EditTrackSequence(
    vehicle_project::VehicleProject& project, const SequenceSubject& table, std::size_t index,
    const SequenceEdit& edit);
[[nodiscard]] MechanicalCheckRefusal LocateTrackGeometryRefusal(
    const configuration::TrackGeometryRecord& geometry,
    const track_geometry::TrackGeometryValidationError& error);

}  // namespace orvd::vehicle_project_editing::internal
