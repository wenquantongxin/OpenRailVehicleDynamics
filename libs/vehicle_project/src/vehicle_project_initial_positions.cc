#include "orvd/vehicle_project/vehicle_project_initial_positions.h"

#include <stdexcept>
#include <utility>

namespace orvd::vehicle_project {

void ImportInitialPositions(VehicleProject& project,
                            const configuration::ResolvedStartupState& startup_state) {
    const configuration::VehicleDefinition& vehicle = project.vehicle_definition;
    const configuration::StartupVehicleBinding& binding = startup_state.vehicle_binding;
    // Identifier equality is what binds a resolved state to a mechanical
    // definition; keeping the identifier current after an edit is the
    // caller's responsibility, as it is for a start-up assembly.
    if (binding.vehicle_name != vehicle.vehicle_name ||
        binding.mechanical_definition_identifier != vehicle.mechanical_definition_identifier) {
        throw std::invalid_argument(
            "vehicle project: the start-up state was resolved for vehicle '" +
            binding.vehicle_name + "' with mechanical definition '" +
            binding.mechanical_definition_identifier + "', but this project's vehicle is '" +
            vehicle.vehicle_name + "' with mechanical definition '" +
            vehicle.mechanical_definition_identifier + "'");
    }

    configuration::InitialPositions positions;
    for (const auto& body : startup_state.free_body_startup_states) {
        positions.free_bodies.push_back({body.body_name,
                                         {body.track_station_from_layout_zero_meters,
                                          body.lateral_offset_in_local_track_frame_meters,
                                          body.vertical_offset_in_local_track_frame_meters},
                                         body.rotation_local_track_from_body});
    }
    for (const auto& joint : startup_state.revolute_joint_startup_states) {
        positions.revolute_joints.push_back({joint.joint_name, joint.position_radians});
    }
    for (const auto& joint : startup_state.ball_rpy_joint_startup_states) {
        positions.ball_rpy_joints.push_back(
            {joint.joint_name, joint.roll_pitch_yaw_angles_radians});
    }
    project.initial_state = {PositionReferenceFrame::kTrack, std::move(positions)};
}

}  // namespace orvd::vehicle_project
