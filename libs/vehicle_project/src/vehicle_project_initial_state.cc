#include "orvd/vehicle_project/vehicle_project_initial_state.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "track_initial_pose.h"

namespace orvd::vehicle_project {

namespace {

const configuration::VehicleContactRecord& ContactDefinition(const VehicleProject& project) {
    if (!project.track) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires the track reference frame");
    }
    if (!project.contact_record) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires a contact record");
    }
    return project.contact_record->definition;
}

using Carrier = configuration::VehicleContactCarrierDeclaration;

const Carrier& RequireCarrier(const configuration::VehicleContactRecord& contact,
                              const std::string& name, std::string Carrier::* member) {
    const auto& carriers = contact.declaration.carriers;
    const auto found = std::ranges::find(carriers, name, member);
    if (found == carriers.end()) {
        throw std::invalid_argument(
            "vehicle project: no contact carrier matches target support forces for '" + name + "'");
    }
    return *found;
}

}  // namespace

void ImportInitialState(VehicleProject& project,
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

    const auto& contact = ContactDefinition(project);
    const auto& profiles = startup_state.wheel_rail_binding;
    if (profiles.wheel_profile_identifier != contact.wheel.profile.profile_identifier ||
        profiles.wheel_rail_contact_strategy_identifier !=
            contact.computation.contact_strategy_identifier) {
        throw std::invalid_argument(
            "vehicle project: the start-up wheel profile or contact strategy differs from the "
            "contact record");
    }

    ProjectInitialState initial{
        .load_condition_identifier = startup_state.load_condition_identifier,
        .revolute_joints = startup_state.revolute_joint_startup_states,
        .ball_rpy_joints = startup_state.ball_rpy_joint_startup_states,
        .series_spring_viscous_dampers = startup_state.series_spring_viscous_damper_force_states,
        .point_to_point_series_spring_bilinear_dampers =
            startup_state.point_to_point_series_spring_bilinear_damper_force_states,
        .translational_spring_dampers = startup_state.translational_spring_damper_nominal_forces};
    for (const auto& body : startup_state.free_body_startup_states) {
        initial.free_bodies.push_back(
            {body.body_name, configuration::internal::TrackPositionOf(body),
             body.rotation_local_track_from_body,
             body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second,
             body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second});
    }
    for (const auto& target : startup_state.wheel_pair_target_support_forces) {
        const auto& carrier =
            RequireCarrier(contact, target.station_reference_body_name, &Carrier::body_name);
        initial.contact_carriers.push_back({carrier.carrier_name, target.left_support_force_newtons,
                                            target.right_support_force_newtons});
    }
    project.initial_state = std::move(initial);
    project.gravitational_acceleration_meters_per_second_squared =
        startup_state.gravitational_acceleration_meters_per_second_squared;
    project.contact_record->rail_profile_vertical_datum = {
        profiles.rail_profile_identifier,
        startup_state.rail_profile_reference_vertical_offset_meters};
}

configuration::ResolvedStartupState GenerateResolvedStartupState(const VehicleProject& project) {
    const auto& initial = project.initial_state;
    const auto& contact = ContactDefinition(project);
    if (!project.gravitational_acceleration_meters_per_second_squared) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires gravitational acceleration");
    }
    const auto& vehicle = project.vehicle_definition;
    RequireInitialStateInvariants(project);
    const auto& datum = project.contact_record->rail_profile_vertical_datum;
    configuration::ResolvedStartupState state{
        .vehicle_binding = {vehicle.vehicle_name, vehicle.mechanical_definition_identifier},
        .wheel_rail_binding = {contact.wheel.profile.profile_identifier,
                               datum.rail_profile_identifier,
                               contact.computation.contact_strategy_identifier},
        .load_condition_identifier = initial.load_condition_identifier,
        .gravitational_acceleration_meters_per_second_squared =
            *project.gravitational_acceleration_meters_per_second_squared,
        .rail_profile_reference_vertical_offset_meters = datum.offset_meters,
        .wheel_pair_target_support_forces = {},
        .free_body_startup_states = {},
        .revolute_joint_startup_states = initial.revolute_joints,
        .ball_rpy_joint_startup_states = initial.ball_rpy_joints,
        .series_spring_viscous_damper_force_states = initial.series_spring_viscous_dampers,
        .point_to_point_series_spring_bilinear_damper_force_states =
            initial.point_to_point_series_spring_bilinear_dampers,
        .translational_spring_damper_nominal_forces = initial.translational_spring_dampers};
    for (const auto& body : initial.free_bodies) {
        auto& startup_body = state.free_body_startup_states.emplace_back(configuration::FreeBodyStartupState{
            .body_name = body.body_name,
            .rotation_local_track_from_body = body.rotation_reference_from_body,
            .body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second =
                body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second,
            .body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second =
                body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second});
        configuration::internal::SetTrackPosition(startup_body, body.position_meters);
    }
    for (const auto& target : initial.contact_carriers) {
        const auto& carrier = RequireCarrier(contact, target.carrier_name, &Carrier::carrier_name);
        state.wheel_pair_target_support_forces.push_back({carrier.body_name,
                                                          target.left_support_force_newtons,
                                                          target.right_support_force_newtons});
    }
    return state;
}

configuration::InitialPositions ExtractInitialPositions(const ProjectInitialState& state) {
    configuration::InitialPositions positions;
    for (const auto& body : state.free_bodies) {
        positions.free_bodies.push_back(
            {body.body_name, body.position_meters, body.rotation_reference_from_body});
    }
    for (const auto& joint : state.revolute_joints) {
        positions.revolute_joints.push_back({joint.joint_name, joint.position_radians});
    }
    for (const auto& joint : state.ball_rpy_joints) {
        positions.ball_rpy_joints.push_back(
            {joint.joint_name, joint.roll_pitch_yaw_angles_radians});
    }
    return positions;
}

}  // namespace orvd::vehicle_project
