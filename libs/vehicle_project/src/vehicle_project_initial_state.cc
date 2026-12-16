#include "orvd/vehicle_project/vehicle_project_initial_state.h"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <utility>

#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "configuration_identifier_validation.h"
#include "project_assembly_declarations.h"
#include "project_startup_record_location.h"
#include "track_initial_pose.h"
#include "vehicle_project_initial_state_fields.h"

namespace orvd::vehicle_project {

void RequireTrackForContactStartup(const VehicleProject& project) {
    if (!project.track) {
        throw std::invalid_argument(
            "$.run.track is null: a resolved start-up state requires the track reference frame");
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
};

using Binding = configuration::StartupWheelRailBinding;
const auto kStartupBindingFields = std::to_array<StartupBindingField>({
    {"wheel_profile_identifier", &Binding::wheel_profile_identifier,
     typeid(configuration::VehicleWheelContactConfiguration), "profile.profile_identifier"},
    {"rail_profile_identifier", &Binding::rail_profile_identifier, typeid(VehicleProject),
     "rail_profile_identifier"},
    {"wheel_rail_contact_strategy_identifier", &Binding::wheel_rail_contact_strategy_identifier,
     typeid(configuration::VehicleContactComputationSettings), "contact_strategy_identifier"},
});

Binding WheelRailBinding(const configuration::VehicleWheelContactConfiguration& wheel,
                         const RailProfileVerticalDatum& rail,
                         const configuration::VehicleContactComputationSettings& computation) {
    return {wheel.profile.identifier(), rail.rail_profile_identifier,
            computation.contact_strategy_identifier};
}

FreeBodyInitialState EditableBody(const configuration::FreeBodyStartupState& body) {
    return {body.body_name, configuration::internal::TrackPositionOf(body),
            body.rotation_local_track_from_body,
            body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second,
            body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second};
}

FreeBodyInitialState EditableBody(const configuration::WorldBodyInitialState& body) {
    return {body.world_pose.body_name, body.world_pose.position_meters,
            body.world_pose.rotation_reference_from_body,
            body.origin_velocity_in_world_meters_per_second,
            body.angular_velocity_in_body_radians_per_second};
}

// A vehicle whose whole initial state a resolved start-up state can hold.
void RequireStartupStateCanHold(const configuration::VehicleDefinition& vehicle) {
    if (!vehicle.point_to_point_hysteretic_springs.empty())
        throw std::invalid_argument(
            "vehicle project: a resolved start-up state cannot state the nominal force of "
            "point-to-point hysteretic spring '" +
            vehicle.point_to_point_hysteretic_springs.front().name + "'");
}

// Support loads in the assembly name the body, while the editable state names its carrier.
std::string CarrierAddressForBody(const VehicleProject& project, const std::string& address) {
    std::string_view local = address;
    std::span<const SubsystemInstance> instances = project.subsystems;
    const SubsystemDefinition* definition = nullptr;
    for (auto separator = local.find('/'); separator != local.npos; separator = local.find('/')) {
        const auto instance = std::ranges::find(instances, local.substr(0, separator),
                                                &SubsystemInstance::name);
        definition = &instance->model;
        instances = definition->subsystems;
        local.remove_prefix(separator + 1);
    }
    const auto& declaration = definition ? *definition->wheel_rail_contact_declaration
                                         : project.contact_record->definition.declaration;
    return address.substr(0, address.size() - local.size()) +
           kCarrierOfBody.Require(declaration.carriers, std::string(local));
}

// Replaces the record of the object at the full address that `found` carries, in the
// instance that declares it.
template <typename Row>
void Replace(VehicleProject& project, Row found, std::vector<Row> ProjectInitialState::* records,
             std::string Row::* name) {
    const std::string address = found.*name;
    const auto separator = address.rfind('/');
    auto& state = separator == address.npos
                      ? project.initial_state
                      : *SubsystemInstanceAt(project.subsystems, address.substr(0, separator))
                             .model.initial_state;
    found.*name = address.substr(separator + 1);
    auto& record = *std::ranges::find(state.*records, found.*name, name);
    record = std::move(found);
}

void RecordWheelLoads(VehicleProject& project,
                      const std::vector<configuration::WheelPairTargetSupportForces>& loads) {
    for (const auto& [body, left, right] : loads)
        Replace(project,
                CarrierTargetSupportForces{CarrierAddressForBody(project, body), left, right},
                &ProjectInitialState::contact_carriers,
                &CarrierTargetSupportForces::carrier_name);
}

}  // namespace

configuration::StartupWheelRailBinding StartupBindingFrom(const ProjectContactRecord& record) {
    return WheelRailBinding(record.definition.wheel, record.rail_profile_vertical_datum,
                            record.definition.computation);
}

void internal::RequireProjectContactRunIdentifiers(const ProjectRunSettings& run) {
    const auto require = [](std::type_index record, std::string_view field, const std::string& value) {
        configuration::internal::WithRecordLocation(record, {}, [&] {
            configuration::internal::RequireConfigurationIdentifier(value, field, "logical identity");
        }, field);
    };
    const auto& settings = *run.wheel_rail_contact;
    const auto binding = WheelRailBinding(settings.wheel, settings.rail_profile_vertical_datum,
                                          settings.computation);
    for (const auto& field : kStartupBindingFields)
        require(field.source_record, field.source_property, binding.*field.member);
    require(typeid(VehicleProject), "load_condition_identifier", run.load_condition_identifier);
}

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
        return {typeid(CarrierTargetSupportForces), CarrierAddressForBody(project, name), field};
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
    if (type == typeid(wheel_rail_contact::ProfilePoints))
        return {typeid(configuration::VehicleWheelContactConfiguration), {}, "profile.profile_identifier"};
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
    RequireStartupStateCanHold(vehicle);

    ProjectInitialState initial{
        .reference_frame = InitialStateReferenceFrame::kTrack,
        .revolute_joints = startup_state.revolute_joint_startup_states,
        .ball_rpy_joints = startup_state.ball_rpy_joint_startup_states,
        .series_spring_viscous_dampers = startup_state.series_spring_viscous_damper_force_states,
        .point_to_point_series_spring_bilinear_dampers =
            startup_state.point_to_point_series_spring_bilinear_damper_force_states,
        .translational_spring_dampers = startup_state.translational_spring_damper_nominal_forces};
    for (const auto& body : startup_state.free_body_startup_states)
        initial.free_bodies.push_back(EditableBody(body));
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

void SetRailOffsetIfPresent(VehicleProject& project, double offset_meters) {
    auto* datum = RootRailDatum(project);
    if (!datum)
        return;
    datum->offset_meters = offset_meters;
    if (project.track)
        datum->rail_profile_identifier = project.track->cross_section.rail_profile.identifier();
}

void RecordPreload(
    VehicleProject& project,
    const std::vector<configuration::TranslationalSpringDamperNominalForce>& nominal_forces,
    const std::vector<configuration::PointToPointHystereticSpringNominalForce>& axial_nominal_forces,
    const std::vector<configuration::WheelPairTargetSupportForces>& support_forces) {
    for (const auto& force : nominal_forces)
        Replace(project, force, &ProjectInitialState::translational_spring_dampers,
                &configuration::TranslationalSpringDamperNominalForce::element_name);
    for (const auto& force : axial_nominal_forces)
        Replace(project, force, &ProjectInitialState::point_to_point_hysteretic_springs,
                &configuration::PointToPointHystereticSpringNominalForce::element_name);
    RecordWheelLoads(project, support_forces);
}

void RecordRunningStart(VehicleProject& project,
                        const configuration::MechanicalAssemblyInput& start) {
    namespace cfg = configuration;
    using State = ProjectInitialState;
    const auto replace_all = [&](const auto& rows, auto records, auto name) {
        for (const auto& row : rows) Replace(project, row, records, name);
    };
    for (const auto& block : start.blocks) {
        for (const auto& placed : block.free_bodies)
            std::visit(
                [&](const auto& body) {
                    Replace(project, EditableBody(body), &State::free_bodies,
                            &FreeBodyInitialState::body_name);
                },
                placed);
        replace_all(block.revolute_joints, &State::revolute_joints,
                    &cfg::RevoluteJointStartupState::joint_name);
        replace_all(block.ball_rpy_joints, &State::ball_rpy_joints,
                    &cfg::BallRpyJointStartupState::joint_name);
        replace_all(block.prismatic_joints, &State::prismatic_joints,
                    &cfg::PrismaticJointInitialState::joint_name);
        replace_all(block.series_spring_viscous_dampers, &State::series_spring_viscous_dampers,
                    &cfg::SeriesSpringViscousDamperForceState::element_name);
        replace_all(block.point_to_point_series_spring_bilinear_dampers,
                    &State::point_to_point_series_spring_bilinear_dampers,
                    &cfg::PointToPointSeriesSpringBilinearDamperForceState::element_name);
        replace_all(block.tyre_lateral_forces, &State::tyre_lateral_forces,
                    &cfg::TyreLateralForceInitialState::tyre_name);
        RecordWheelLoads(project, block.wheel_pair_target_support_forces);
    }
}

configuration::FreeBodyStartupState FreeBodyInitialState::TrackStartupState() const {
    configuration::FreeBodyStartupState body{
        .body_name = body_name,
        .rotation_local_track_from_body = rotation_reference_from_body,
        .body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second =
            body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second,
        .body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second =
            body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second};
    configuration::internal::SetTrackPosition(body, position_meters);
    return body;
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
    RequireStartupStateCanHold(vehicle);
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
    for (const auto& body : initial.free_bodies)
        state.free_body_startup_states.push_back(body.TrackStartupState());
    for (const auto& target : initial.contact_carriers) {
        const auto& body =
            kBodyOfCarrier.Require(contact.declaration.carriers, target.carrier_name);
        state.wheel_pair_target_support_forces.push_back(
            {body, target.left_support_force_newtons, target.right_support_force_newtons});
    }
    return state;
}

}  // namespace orvd::vehicle_project
