#include "orvd/vehicle_project/vehicle_project_initial_state.h"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "project_startup_record_location.h"
#include "track_initial_pose.h"
#include "vehicle_project_initial_state_fields.h"

namespace orvd::vehicle_project {

void RequireTrackForContactStartup(const VehicleProject& project) {
    if (!project.track) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires the track reference frame. "
            "Wheel-rail contact cannot run without a line at $.run.track");
    }
}

namespace {

const configuration::VehicleContactRecord& ContactDefinition(const VehicleProject& project) {
    RequireTrackForContactStartup(project);
    if (!project.contact_record) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires a contact record");
    }
    return project.contact_record->definition;
}

using Carrier = configuration::VehicleContactCarrierDeclaration;

struct CarrierNameBinding {
    std::string Carrier::* from;
    std::string Carrier::* to;

    const std::string* Find(std::span<const Carrier> carriers, const std::string& name) const {
        const auto carrier = std::ranges::find(carriers, name, from);
        return carrier == carriers.end() ? nullptr : &((*carrier).*to);
    }

    const std::string& Require(std::span<const Carrier> carriers, const std::string& name) const {
        if (const auto* match = Find(carriers, name))
            return *match;
        throw std::invalid_argument(
            "vehicle project: no contact carrier matches target support forces for '" + name + "'");
    }
};

constexpr CarrierNameBinding kBodyOfCarrier{&Carrier::carrier_name, &Carrier::body_name};
constexpr CarrierNameBinding kCarrierOfBody{kBodyOfCarrier.to, kBodyOfCarrier.from};

struct StartupBindingField {
    std::string_view key;
    std::string configuration::StartupWheelRailBinding::* member;
    std::type_index source_record;
    const char* source_property;
    const std::string& (*read)(const ProjectContactRecord&);
};

using Binding = configuration::StartupWheelRailBinding;
const auto kStartupBindingFields = std::to_array<StartupBindingField>({
    {"wheel_profile_identifier", &Binding::wheel_profile_identifier,
     typeid(configuration::VehicleWheelContactConfiguration), "profile.profile_identifier",
     [](const ProjectContactRecord& record) -> const auto& {
         return record.definition.wheel.profile.profile_identifier;
     }},
    {"rail_profile_identifier", &Binding::rail_profile_identifier, typeid(VehicleProject),
     "rail_profile_identifier",
     [](const ProjectContactRecord& record) -> const auto& {
         return record.rail_profile_vertical_datum.rail_profile_identifier;
     }},
    {"wheel_rail_contact_strategy_identifier", &Binding::wheel_rail_contact_strategy_identifier,
     typeid(configuration::VehicleContactComputationSettings), "contact_strategy_identifier",
     [](const ProjectContactRecord& record) -> const auto& {
         return record.definition.computation.contact_strategy_identifier;
     }},
});

configuration::StartupWheelRailBinding StartupBindingFrom(const ProjectContactRecord& record) {
    Binding binding;
    for (const auto& field : kStartupBindingFields)
        binding.*field.member = field.read(record);
    return binding;
}

}  // namespace

configuration::internal::RecordLocation internal::ProjectSourceOfStartupField(
    const VehicleProject& project, const configuration::internal::RecordLocation& location) {
    const auto& [type, name, field] = location;
    if (type == typeid(configuration::FreeBodyStartupState)) {
        if (field == "track_station_meters")
            return {typeid(FreeBodyInitialState), name, kInitialBodyPosition.key};
        if (field ==
            "body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second")
            return {typeid(FreeBodyInitialState), name, kInitialBodyVelocity.key};
        return {typeid(FreeBodyInitialState), name, {}};
    }
    if (type == typeid(configuration::WheelPairTargetSupportForces)) {
        if (const auto* carrier =
                kCarrierOfBody.Find(project.contact_record->definition.declaration.carriers, name))
            return {typeid(CarrierTargetSupportForces), *carrier, field};
    }
    if (type == typeid(Binding)) {
        const auto source =
            std::ranges::find(kStartupBindingFields, field, &StartupBindingField::key);
        if (source != kStartupBindingFields.end())
            return {source->source_record, {}, source->source_property};
    }
    if (type == typeid(configuration::StartupVehicleBinding))
        return {typeid(configuration::VehicleDefinition), {}, field};
    if (type == typeid(configuration::ResolvedStartupState) ||
        type == typeid(RailProfileVerticalDatum))
        return {typeid(VehicleProject), {}, field};
    if (type == typeid(configuration::ContactProfileReference))
        return {typeid(configuration::VehicleWheelContactConfiguration), {}, "profile." + field};
    return location;
}

ProjectInitialState ProjectInitialState::FromResolvedStartup(
    const configuration::VehicleDefinition& vehicle, std::span<const Carrier> carriers,
    const configuration::ResolvedStartupState& startup_state) {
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

    ProjectInitialState initial{
        .reference_frame = InitialStateReferenceFrame::kTrack,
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
        const auto& carrier = kCarrierOfBody.Require(carriers, target.station_reference_body_name);
        initial.contact_carriers.push_back(
            {carrier, target.left_support_force_newtons, target.right_support_force_newtons});
    }
    return initial;
}

RailProfileVerticalDatum RailProfileVerticalDatum::FromResolvedStartup(
    const configuration::ResolvedStartupState& state) {
    return {state.wheel_rail_binding.rail_profile_identifier,
            state.rail_profile_reference_vertical_offset_meters};
}

void ImportInitialState(VehicleProject& project,
                        const configuration::ResolvedStartupState& startup_state) {
    const auto& contact = ContactDefinition(project);
    auto initial = ProjectInitialState::FromResolvedStartup(
        project.vehicle_definition, contact.declaration.carriers, startup_state);
    const auto& profiles = startup_state.wheel_rail_binding;
    const auto expected = StartupBindingFrom(*project.contact_record);
    if (profiles.wheel_profile_identifier != expected.wheel_profile_identifier ||
        profiles.wheel_rail_contact_strategy_identifier !=
            expected.wheel_rail_contact_strategy_identifier) {
        throw std::invalid_argument(
            "vehicle project: the start-up wheel profile or contact strategy differs from the "
            "contact record");
    }

    initial.load_condition_identifier = startup_state.load_condition_identifier;
    project.initial_state = std::move(initial);
    project.gravitational_acceleration_meters_per_second_squared =
        startup_state.gravitational_acceleration_meters_per_second_squared;
    project.contact_record->rail_profile_vertical_datum =
        RailProfileVerticalDatum::FromResolvedStartup(startup_state);
}

configuration::ResolvedStartupState GenerateResolvedStartupState(const VehicleProject& project) {
    const auto& initial = project.initial_state;
    const auto& contact = ContactDefinition(project);
    if (initial.reference_frame != InitialStateReferenceFrame::kTrack) {
        throw std::invalid_argument(
            "$.model.initial_state.reference_frame: contact carriers require track coordinates");
    }
    if (!project.gravitational_acceleration_meters_per_second_squared) {
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state requires gravitational acceleration");
    }
    const auto& vehicle = project.vehicle_definition;
    RequireInitialStateInvariants(project);
    const auto& datum = project.contact_record->rail_profile_vertical_datum;
    configuration::ResolvedStartupState state{
        .vehicle_binding = {vehicle.vehicle_name, vehicle.mechanical_definition_identifier},
        .wheel_rail_binding = StartupBindingFrom(*project.contact_record),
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
        auto& startup_body =
            state.free_body_startup_states.emplace_back(configuration::FreeBodyStartupState{
                .body_name = body.body_name,
                .rotation_local_track_from_body = body.rotation_reference_from_body,
                .body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second =
                    body.*internal::kInitialBodyVelocity.member,
                .body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second =
                    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second});
        configuration::internal::SetTrackPosition(startup_body,
                                                  body.*internal::kInitialBodyPosition.member);
    }
    for (const auto& target : initial.contact_carriers) {
        const auto& body =
            kBodyOfCarrier.Require(contact.declaration.carriers, target.carrier_name);
        state.wheel_pair_target_support_forces.push_back(
            {body, target.left_support_force_newtons, target.right_support_force_newtons});
    }
    return state;
}

}  // namespace orvd::vehicle_project
