#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <span>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"

namespace orvd::vehicle_project_editing::internal {

struct PreviewTrack {
    const track_geometry::TrackGeometry& line;
    const vehicle_project::ProjectTrack& record;
    std::span<const configuration::ResolvedBodyPlacement> body_placements;
    const std::array<wheel_rail_contact::LaidRailProfile, 2>& rails;
    const vehicle_project::ProjectContactSettings* contact;
    const configuration::SpatialField* irregularity{};
};

void DrawProjectTrack(const PreviewTrack& track, double first, double last,
                      VehicleProjectPreview& preview);

// Draw the assembled positions, using the declarations' original object addresses for selection.
[[nodiscard]] VehicleProjectPreview ComputeVehicleProjectPreview(
    const Eigen::VectorXd& positions, std::optional<std::array<double, 2>> track_station_range,
    const configuration::MechanicalAssemblyInput& input,
    const configuration::VehicleWheelContactConfiguration* wheel,
    const multibody_model::MultibodyModel& model, const std::optional<PreviewTrack>& track,
    std::uint64_t project_revision);

}  // namespace orvd::vehicle_project_editing::internal
