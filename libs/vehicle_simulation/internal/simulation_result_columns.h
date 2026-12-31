#pragma once

#include <array>
#include <ostream>
#include <span>
#include <string_view>

#include "orvd/scene_observation/body_state.h"

namespace orvd::vehicle_simulation {

inline constexpr char kObservationsFile[] = "observations.tsv";
inline constexpr char kContinuousStatesFile[] = "continuous_states.tsv";
inline constexpr char kTyreObservationsFile[] = "tyre_observations.tsv";
inline constexpr char kCouplingTorquesFile[] = "coupling_torques.tsv";
inline constexpr char kCouplingForcesFile[] = "coupling_forces.tsv";
inline constexpr char kJointReactionsFile[] = "joint_reactions.tsv";
inline constexpr char kJointReactionUniquenessFile[] = "joint_reaction_uniqueness.tsv";
inline constexpr char kTyreFrame[] = "tyre_forward_left_up";
inline constexpr char kContactPatchesFile[] = "contact_patches.tsv";
inline constexpr char kContactSolverPatchesFile[] = "contact_solver_patches.tsv";
inline constexpr char kLinearDampersFile[] = "point_to_point_linear_spring_dampers.tsv";
inline constexpr char kHystereticSpringsFile[] = "point_to_point_hysteretic_springs.tsv";
inline constexpr char kPointPlaneContactsFile[] = "point_plane_contacts.tsv";
inline constexpr char kRevoluteSpringDampersFile[] = "revolute_spring_dampers.tsv";
inline constexpr char kRevoluteSpringDamperCommandsFile[] = "revolute_spring_damper_commands.tsv";
inline constexpr char kPrescribedForcesFile[] = "prescribed_forces.tsv";

inline constexpr std::array kObservationJoinKey{"sample_index", "time_nanoseconds"};
inline constexpr char kTimeSecondsColumn[] = "time_seconds";
inline constexpr char kInterfaceNameColumn[] = "interface_name";
inline constexpr char kPatchOrdinalColumn[] = "patch_ordinal";
inline constexpr char kJointNameColumn[] = "joint_name";
inline constexpr char kElementNameColumn[] = "element_name";
inline constexpr char kPositionColumnPrefix[] = "q.";
inline constexpr char kVelocityColumnPrefix[] = "v.";
inline constexpr char kInternalStateColumnPrefix[] = "z.";

enum class ResultColumnFrame { kScalar, kWorld, kTrack, kCarrierTrack, kContact, kTyre };

// Column names are complete quantities. In a wide table the owner precedes
// the final dot; its own name can contain dots. Arrays are in TSV order.
struct ResultColumn {
    const char* name;
    const char* unit;
    ResultColumnFrame frame = ResultColumnFrame::kScalar;
    const char* metadata_key = nullptr;
};
inline constexpr ResultColumn kBodyTrackColumns[]{
    {"track_station_meters", "m", ResultColumnFrame::kTrack, "station_column"},
    {"lateral_meters", "m", ResultColumnFrame::kTrack, "lateral_column"},
    {"yaw_radians", "rad", ResultColumnFrame::kTrack, "yaw_column"}};
inline constexpr ResultColumn kNormalForceColumn{
    "normal_force_newtons", "N", ResultColumnFrame::kScalar, "normal_force_column"};
inline constexpr ResultColumn kContactInterfaceColumns[]{
    {"rail_profile_reference_marker_track_station_meters", "m", ResultColumnFrame::kTrack, "station_column"},
    {"contact_patch_count", "1", ResultColumnFrame::kScalar, "patch_count_column"},
    {"vertical_support_force_on_wheel_newtons", "N", ResultColumnFrame::kCarrierTrack, "support_force_column"},
    kNormalForceColumn};
inline constexpr ResultColumn kContactForceColumns[]{
    {"total_force_on_wheel_in_carrier_track_frame_x_newtons", "N", ResultColumnFrame::kCarrierTrack, "x"},
    {"total_force_on_wheel_in_carrier_track_frame_y_newtons", "N", ResultColumnFrame::kCarrierTrack, "y"},
    {"total_force_on_wheel_in_carrier_track_frame_z_newtons", "N", ResultColumnFrame::kCarrierTrack, "z"}};
inline constexpr ResultColumn kPrimaryPatchColumns[]{
    {"primary_patch_ordinal", "1"}, {"primary_patch_normal_force_newtons", "N"},
    {"longitudinal_force_on_wheel_newtons", "N", ResultColumnFrame::kContact},
    {"lateral_force_on_wheel_newtons", "N", ResultColumnFrame::kContact}};
inline constexpr ResultColumn kWorldBodyColumns[]{
    {"position_x_meters", "m", ResultColumnFrame::kWorld},
    {"position_y_meters", "m", ResultColumnFrame::kWorld},
    {"position_z_meters", "m", ResultColumnFrame::kWorld},
    {"orientation_w", "1", ResultColumnFrame::kWorld},
    {"orientation_x", "1", ResultColumnFrame::kWorld},
    {"orientation_y", "1", ResultColumnFrame::kWorld},
    {"orientation_z", "1", ResultColumnFrame::kWorld},
    {"linear_velocity_x_meters_per_second", "m/s", ResultColumnFrame::kWorld},
    {"linear_velocity_y_meters_per_second", "m/s", ResultColumnFrame::kWorld},
    {"linear_velocity_z_meters_per_second", "m/s", ResultColumnFrame::kWorld},
    {"angular_velocity_x_radians_per_second", "rad/s", ResultColumnFrame::kWorld},
    {"angular_velocity_y_radians_per_second", "rad/s", ResultColumnFrame::kWorld},
    {"angular_velocity_z_radians_per_second", "rad/s", ResultColumnFrame::kWorld}};
inline constexpr ResultColumn kContactPatchColumns[]{
    kNormalForceColumn,
    {"longitudinal_force_on_wheel_in_contact_frame_newtons", "N", ResultColumnFrame::kContact},
    {"lateral_force_on_wheel_in_contact_frame_newtons", "N", ResultColumnFrame::kContact},
    {"contact_frame_angle_radians", "rad", ResultColumnFrame::kCarrierTrack},
    {"contact_point_in_carrier_track_frame_x_meters", "m", ResultColumnFrame::kCarrierTrack},
    {"contact_point_in_carrier_track_frame_y_meters", "m", ResultColumnFrame::kCarrierTrack},
    {"contact_point_in_carrier_track_frame_z_meters", "m", ResultColumnFrame::kCarrierTrack},
    {"force_on_wheel_in_carrier_track_frame_x_newtons", "N", ResultColumnFrame::kCarrierTrack},
    {"force_on_wheel_in_carrier_track_frame_y_newtons", "N", ResultColumnFrame::kCarrierTrack},
    {"force_on_wheel_in_carrier_track_frame_z_newtons", "N", ResultColumnFrame::kCarrierTrack}};
// Of the rail on the wheel, about the patch's contact point. The contact theory's own
// columns follow these in its table.
inline constexpr ResultColumn kContactPatchMomentColumns[]{
    {"moment_on_wheel_about_contact_point_in_carrier_track_frame_x_newton_metres", "N·m",
     ResultColumnFrame::kCarrierTrack},
    {"moment_on_wheel_about_contact_point_in_carrier_track_frame_y_newton_metres", "N·m",
     ResultColumnFrame::kCarrierTrack},
    {"moment_on_wheel_about_contact_point_in_carrier_track_frame_z_newton_metres", "N·m",
     ResultColumnFrame::kCarrierTrack}};
// The parent acts on the child. Components use world axes; moments are about the child joint origin.
// For spatial constraints the body of the first frame acts on that of the second,
// about the origin of the second frame.
inline constexpr ResultColumn kJointReactionColumns[]{
    {"force_x_newtons", "N", ResultColumnFrame::kWorld},
    {"force_y_newtons", "N", ResultColumnFrame::kWorld},
    {"force_z_newtons", "N", ResultColumnFrame::kWorld},
    {"torque_x_newton_metres", "N·m", ResultColumnFrame::kWorld},
    {"torque_y_newton_metres", "N·m", ResultColumnFrame::kWorld},
    {"torque_z_newton_metres", "N·m", ResultColumnFrame::kWorld}};
// In the same order as kJointReactionColumns.
inline constexpr ResultColumn kJointReactionUniquenessColumns[]{
    {"force_x_unique", "1"}, {"force_y_unique", "1"}, {"force_z_unique", "1"},
    {"torque_x_unique", "1"}, {"torque_y_unique", "1"}, {"torque_z_unique", "1"}};
inline constexpr ResultColumn kTyreColumns[]{
    {"normal_force_newtons", "N", ResultColumnFrame::kTyre},
    {"longitudinal_force_newtons", "N", ResultColumnFrame::kTyre},
    {"longitudinal_slip", "1", ResultColumnFrame::kTyre},
    {"sideslip_tangent", "1", ResultColumnFrame::kTyre},
    {"travel_angle_radians", "rad", ResultColumnFrame::kTyre},
    {"spin_radians_per_second", "rad/s", ResultColumnFrame::kTyre}};
inline constexpr ResultColumn kElementLength{"length_meters", "m"};
inline constexpr ResultColumn kElementLengthRate{"length_rate_meters_per_second", "m/s"};
inline constexpr ResultColumn kSpringForce{"spring_force_newtons", "N"};
inline constexpr ResultColumn kElementForce{"force_newtons", "N"};
inline constexpr ResultColumn kElementTorque{"torque_newton_metres", "N·m"};
// A coordinate coupling applies one signed load along each named joint axis.
inline constexpr ResultColumn kIsUnique{"is_unique", "1"};
inline constexpr ResultColumn kCouplingTorqueColumns[]{kElementTorque, kIsUnique};
inline constexpr ResultColumn kCouplingForceColumns[]{kElementForce, kIsUnique};
inline constexpr ResultColumn kLinearDamperColumns[]{
    kElementLength, kElementLengthRate, kSpringForce, {"damping_force_newtons", "N"}, kElementForce};
inline constexpr ResultColumn kHystereticSpringColumns[]{
    kElementLength, kElementLengthRate, kSpringForce, {"hysteresis_force_newtons", "N"}, kElementForce};
inline constexpr ResultColumn kPointPlaneContactColumns[]{
    {"penetration_meters", "m"},
    {"penetration_rate_meters_per_second", "m/s"},
    {"slip_speed_meters_per_second", "m/s"},
    kNormalForceColumn,
    {"tangential_force_newtons", "N"},
    {"force_on_point_in_world_x_newtons", "N", ResultColumnFrame::kWorld},
    {"force_on_point_in_world_y_newtons", "N", ResultColumnFrame::kWorld},
    {"force_on_point_in_world_z_newtons", "N", ResultColumnFrame::kWorld}};
inline constexpr ResultColumn kRevoluteSpringDamperColumns[]{kElementTorque};
inline constexpr ResultColumn kRevoluteSpringDamperCommandColumns[]{
    {"nominal_angle_radians", "rad"},
    {"nominal_angular_velocity_radians_per_second", "rad/s"},
    {"additional_torque_newton_metres", "N·m"}};
inline constexpr ResultColumn kPrescribedForceColumns[]{
    {"applied_force_newtons", "N"},
    {"force_on_opposite_in_world_x_newtons", "N", ResultColumnFrame::kWorld},
    {"force_on_opposite_in_world_y_newtons", "N", ResultColumnFrame::kWorld},
    {"force_on_opposite_in_world_z_newtons", "N", ResultColumnFrame::kWorld},
    {"application_point_in_world_x_meters", "m", ResultColumnFrame::kWorld},
    {"application_point_in_world_y_meters", "m", ResultColumnFrame::kWorld},
    {"application_point_in_world_z_meters", "m", ResultColumnFrame::kWorld}};

inline void WriteWorldBodyState(std::ostream& output, const scene_observation::BodyState& body) {
    for (double value : body.position_meters)
        output << '\t' << value;
    for (double value : body.orientation_wxyz)
        output << '\t' << value;
    for (double value : body.linear_velocity_meters_per_second)
        output << '\t' << value;
    for (double value : body.angular_velocity_radians_per_second)
        output << '\t' << value;
}

inline void WriteSampleColumns(std::ostream& output) {
    for (const auto key : kObservationJoinKey)
        output << key << '\t';
    output << kTimeSecondsColumn;
}

inline void WriteQuantityColumns(std::ostream& output, std::span<const ResultColumn> columns,
                                 std::string_view owner = {}) {
    for (const auto& column : columns) {
        output << '\t';
        if (!owner.empty())
            output << owner << '.';
        output << column.name;
    }
}

}  // namespace orvd::vehicle_simulation
