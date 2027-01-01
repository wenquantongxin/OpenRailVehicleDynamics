#include <Eigen/Core>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_project/configuration_record_comparison.h"
#include "vehicle_project/vehicle_project_comparison.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// Structural edits on the bundled vehicles, verified against records built
// here from the loaded ones rather than against recorded outputs: a force
// element added to GZ18 is exactly one more record and comes and goes with
// undo and redo; removing an IRW wheel body, a GZ18 wheelset or either car
// body takes exactly what refers to it, transitively, as the consequences said
// beforehand, with the records that followed it; renaming a body renames it
// wherever it is referred to, its contact carrier of the same name keeping its
// own name, and its initial pose, visual parts and group
// membership follow, by kind, and GZ18 with its car body renamed passes the
// check; every edit the contract refuses is refused by element and property
// and changes nothing; edits alone give a GZ18 bogie a third axle that passes
// the check and is drawn with two more wheels; an optional reference is set
// and cleared; the check asks a new damper for its direction and its curve until
// both are set; a project whose contact record does not fit is repaired one edit at
// a time; new bodies and bodies losing their last shape get a cube; and every axis token is
// one the check accepts.

namespace {

using namespace orvd;
using configuration_record_comparison::Same;
using editing_verification::FindInitialPose;
using editing_verification::PlacedProject;
using editing_verification::PlacedProjectWithContact;
using editing_verification::ReferenceVehicle;
using editing_verification::Require;
using editing_verification::RequireAccepted;
using editing_verification::RequireCheckPasses;
using editing_verification::RequireRefused;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;
using vehicle_project_comparison::SameProject;
using vehicle_project_editing::ElementOwnName;
using vehicle_project_editing::FreeInWorldAttachment;
using vehicle_project_editing::MechanicalCheckReport;
using vehicle_project_editing::PropertyToken;
using vehicle_project_editing::PropertyValue;
using vehicle_project_editing::PropertyValuesByName;
using vehicle_project_editing::ReferencedElementName;
using vehicle_project_editing::VehicleProjectEditingSession;
using vehicle_project_editing::VehicleProjectPreview;

// The record of `records` named `name`.
template <typename Record>
const Record& Named(const std::vector<Record>& records, std::string_view name) {
    const auto found = std::ranges::find(records, name, &Record::name);
    Require(found != records.end(), "no record is named '" + std::string(name) + "'");
    return *found;
}

// Every element of the project in outline order.
std::vector<ElementReference> Outline(const VehicleProject& project) {
    std::vector<ElementReference> elements;
    for (const ElementKind kind : vehicle_project::kElementKinds) {
        for (const std::string& name :
             vehicle_project_editing::CollectElementNames(project, kind)) {
            elements.push_back({kind, name});
        }
    }
    return elements;
}

// --- Adding ------------------------------------------------------------------

// A translational spring-damper added beside a GZ18 primary suspension, with
// its ends and values: the generated definition is the original with exactly
// that record appended, undo restores the opened project and redo the edit.
void VerifyAddingAForceElement(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const configuration::VehicleTranslationalSpringDamperDefinition& beside =
        Named(gz18.definition.force_elements.translational_spring_dampers,
              "front_leading_left_primary_suspension");
    const configuration::VehicleTranslationalSpringDamperDefinition added{
        .name = beside.name + "_parallel",
        .reference_frame_name = beside.reference_frame_name,
        .opposite_frame_name = beside.opposite_frame_name,
        .parameters = beside.parameters,
        .force_element_order = NextForceElementOrder(opened.vehicle_definition)};
    const ElementReference element{ElementKind::kTranslationalSpringDamper, added.name};

    const ElementReference created = RequireAccepted(
        session.AddElement(
            element.kind, element.name,
            {{"reference_frame_name", ReferencedElementName{added.reference_frame_name}},
             {"opposite_frame_name", ReferencedElementName{added.opposite_frame_name}},
             {"stiffness_newtons_per_meter", added.parameters.stiffness_newtons_per_meter},
             {"damping_newton_seconds_per_meter",
              added.parameters.damping_newton_seconds_per_meter}}),
        "adding a GZ18 spring-damper");
    Require(created == element && session.revision() == 1 && session.can_undo(),
            "adding a spring-damper did not return it as one edit of one revision");
    configuration::VehicleDefinition expected = vehicle_project::GenerateVehicleDefinition(opened);
    expected.force_elements.translational_spring_dampers.push_back(added);
    Require(Same(expected, vehicle_project::GenerateVehicleDefinition(session.project())),
            "the definition with an added spring-damper is not the original with exactly that "
            "record appended");
    RequireCheckPasses(session, "GZ18 with an added spring-damper");

    session.Undo();
    Require(SameProject(opened, session.project()),
            "undoing the addition did not restore the opened project");
    session.Redo();
    Require(Same(expected, vehicle_project::GenerateVehicleDefinition(session.project())),
            "redoing the addition did not bring the added record back");
}

void VerifyTimeValueEdits(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const forces::TimeValue table = forces::TimeCurve{
        forces::TimeInterpolation::kSmoothStep5, {{-1, 0}, {0.10000000025, 3}}};
    const auto force = RequireAccepted(session.AddElement(ElementKind::kPrescribedForce, "push",
        {{"reference_frame_name", ReferencedElementName{"world"}},
         {"opposite_frame_name", ReferencedElementName{"carbody"}},
         {"direction_in_reference_frame", Eigen::Vector3d{1, 0, 0}},
         {"force_newtons", table}}), "add a prescribed force with a time curve");
    const auto read = [&] {
        const auto& records = session.project().vehicle_definition.force_elements.prescribed_forces;
        return records.back().parameters.force_newtons;
    };
    Require(read() == table && session.revision() == 1, "adding a time curve changed its values");
    session.Undo();
    Require(session.project().vehicle_definition.force_elements.prescribed_forces.empty(),
            "undo left the added force in place");
    session.Redo();
    const auto revision = session.revision();
    Require(!session.SetSubjectProperty(force, "force_newtons", 4.0) &&
                session.revision() == revision && read() == table,
            "a bare number may not discard a time curve");
    RequireAccepted(session.SetSubjectProperty(force, "force_newtons", forces::TimeValue{4.0}),
                    "replace a curve explicitly");
    RequireAccepted(session.SetSubjectProperty(force, "force_newtons", 5.0), "edit the constant");
    Require(read() == forces::TimeValue{5.0}, "a constant no longer accepts a number");
    session.Undo();
    session.Undo();
    Require(read() == table, "undo failed to restore the whole curve");
}

void VerifyTorqueCoupleEdits(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const ElementReference drive{ElementKind::kActiveTorqueCouple, "drive"};
    const auto created = RequireAccepted(session.AddElement(drive.kind, drive.name,
        {{"axis_provider_body_name", ReferencedElementName{"front_bogie_frame"}},
         {"driven_body_name", ReferencedElementName{"front_leading_wheelset"}},
         {"reaction_body_name", ReferencedElementName{"carbody"}}}), "adding a torque couple");
    Require(created == drive, "the torque couple must use its channel as its name");
    RequireAccepted(session.SetSubjectProperty(drive, "channel_name", ElementOwnName{"traction"}),
                    "renaming the torque channel");
    const auto& couples = session.project().vehicle_definition.active_torque_couples;
    Require(couples.size() == 1 && couples.front().channel_name == "traction" &&
                couples.front().axis_provider_body_name == "front_bogie_frame" &&
                couples.front().driven_body_name == "front_leading_wheelset" &&
                couples.front().reaction_body_name == "carbody",
            "the renamed channel must keep the three selected bodies");
    RequireCheckPasses(session, "GZ18 with a torque couple");
    RequireAccepted(session.RemoveSubject(ElementReference{drive.kind, "traction"}),
                    "removing the torque couple");
    Require(session.project().vehicle_definition.active_torque_couples.empty(),
            "removing the torque couple left its channel in the model");
}

void VerifySharedAngleChannels(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    using vehicle_project_editing::PropertyText;
    const Eigen::Vector3d origin{0.12, 0.24, 0.36};
    const PropertyValuesByName fields{
        {"parent_frame_name", ReferencedElementName{"carbody"}},
        {"zero_position_in_parent_frame_meters", origin},
        {"zero_rotation_in_parent_frame", vehicle_project_editing::PropertyOrientation{
            .roll_pitch_yaw_radians = Eigen::Vector3d{0, 0, 0.25}}},
        {"axis_in_parent_frame", Eigen::Vector3d{1, 0, 0}},
        {"angle_channel_name", PropertyText{"steer"}}};
    constexpr auto kind = ElementKind::kAngleDrivenFrame;
    const auto left = RequireAccepted(session.AddElement(kind, "left", fields), "add left frame");
    const auto right = RequireAccepted(session.AddElement(kind, "right", fields), "add right frame");
    const auto frames = [&]() -> const auto& { return session.project().vehicle_definition.angle_driven_frames; };
    const auto& frame = Named(frames(), "left");
    Require(frame.zero_position_in_parent_frame_meters == origin &&
                frame.zero_rotation_in_parent_frame(1, 0) > 0.24 &&
                frame.axis_in_parent_frame == Eigen::Vector3d::UnitX() &&
                frame.angle_channel_name == Named(frames(), "right").angle_channel_name,
            "two frames must retain their geometry and share their selected channel");
    RequireCheckPasses(session, "two angle-driven frames sharing a channel");
    RequireAccepted(session.SetSubjectProperty(left, "angle_channel_name", PropertyText{"back"}),
                    "change just the left frame's channel");
    Require(Named(frames(), "left").angle_channel_name == "back" &&
                Named(frames(), "right").angle_channel_name == "steer",
            "editing a channel changed its owner or its other consumer");
    RequireAccepted(session.SetSubjectProperty(left, "name", ElementOwnName{"front"}), "rename frame");
    RequireAccepted(session.RemoveSubject(right), "remove frame");
    Require(frames().size() == 1 && Named(frames(), "front").angle_channel_name == "back",
            "renaming or removing a frame changed the surviving channel");
}

void VerifyTyreParameterEdit(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const auto tyre = RequireAccepted(session.AddElement(ElementKind::kTyreRoadContact, "wheel_tyre",
        {{"wheel_body_name", ReferencedElementName{"front_leading_wheelset"}},
         {"parameters.free_radius_meters", 0.45}, {"lateral_friction", 0.7}}), "add tyre");
    RequireAccepted(session.SetSubjectProperty(tyre, "initial_state.lateral_force_newtons", 35.0),
                    "set tyre initial force");
    const auto before = session.project();
    tyre_road_contact::Fe253Parameters replacement{};
    replacement.free_radius_meters = 0.6;
    RequireAccepted(session.ReplaceTyreParameters(tyre.name, replacement), "replace tyre parameters");
    const auto& contact = session.project().vehicle_definition.tyre_road_contacts.front();
    Require(contact.parameters.free_radius_meters == 0.6 && contact.lateral_friction == 0.7 &&
                contact.longitudinal_friction == 1.0 && contact.wheel_body_name == "front_leading_wheelset" &&
                session.project().initial_state == before.initial_state,
            "loading tyre properties must preserve the wheel, road friction and initial state");
    session.Undo();
    Require(session.project().vehicle_definition.tyre_road_contacts.front().parameters.free_radius_meters == 0.45,
            "undo must restore the original tyre parameters in one edit");
}

// An element owns its initial record throughout the same undoable edits.
void VerifyInitialRecordsFollowEdits(const ReferenceVehicle& gz18) {
    const auto opened = PlacedProjectWithContact(gz18);
    const auto check =
        [&]<ElementKind kind>(
            vehicle_project::ElementKindRecords<kind>, std::string_view name_property,
            const PropertyValuesByName& references,
            typename vehicle_project::ElementKindRecords<kind>::InitialRecord zero_state) {
            using Kind = vehicle_project::ElementKindRecords<kind>;
            VehicleProjectEditingSession session(opened, ORVD_TEST_DATA_ROOT);
            auto expected = opened.initial_state;
            auto& entries = expected.*Kind::kInitialRecords;
            const auto added = RequireAccepted(session.AddElement(kind, "new_element", references),
                                               "adding an element with an initial record");
            auto& entry = entries.emplace_back(std::move(zero_state));
            Require(session.project().initial_state == expected,
                    "creating an element must give it one zero record");
            RequireAccepted(
                session.SetSubjectProperty(added, name_property, ElementOwnName{"renamed_element"}),
                "renaming an element with an initial record");
            entry.*Kind::kInitialName = "renamed_element";
            Require(session.project().initial_state == expected,
                    "initial record did not follow the new name");
            RequireAccepted(session.RemoveSubject(ElementReference{kind, "renamed_element"}),
                            "removing the renamed element");
            Require(session.project().initial_state == opened.initial_state,
                    "removing the owner left its record");
            session.Undo();
            Require(session.project().initial_state == expected,
                    "undo did not restore the renamed record");
            session.Redo();
            Require(session.project().initial_state == opened.initial_state,
                    "redo left the restored record");
        };
    const auto& suspension = gz18.definition.force_elements.translational_spring_dampers.front();
    const PropertyValuesByName ends{
        {"reference_frame_name", ReferencedElementName{suspension.reference_frame_name}},
        {"opposite_frame_name", ReferencedElementName{suspension.opposite_frame_name}}};
    check(vehicle_project::ElementKindRecords<ElementKind::kSeriesSpringViscousDamper>{}, "name",
          ends, {"new_element", 0.0});
    check(
        vehicle_project::ElementKindRecords<ElementKind::kPointToPointSeriesSpringBilinearDamper>{},
        "name", ends, {"new_element", 0.0});
    check(vehicle_project::ElementKindRecords<ElementKind::kTranslationalSpringDamper>{}, "name",
          ends, {"new_element", Eigen::Vector3d::Zero()});
    check(vehicle_project::ElementKindRecords<ElementKind::kPointToPointHystereticSpring>{},
          "name", ends, {"new_element", 0.0, false});
    check(vehicle_project::ElementKindRecords<ElementKind::kContactCarrier>{}, "carrier_name",
          {{"body_name", ReferencedElementName{gz18.definition.rigid_bodies.front().name}}},
          {"new_element", 0.0, 0.0});
    check(vehicle_project::ElementKindRecords<ElementKind::kTyreRoadContact>{}, "name",
          {{"wheel_body_name", ReferencedElementName{"front_leading_wheelset"}}}, {"new_element", 0.0});
}

// --- Removing ----------------------------------------------------------------

bool AmongNames(const std::vector<std::string>& names, const std::string& name) {
    return std::ranges::find(names, name) != names.end();
}

// What removing `body` takes with it, stated here from the records: the body,
// the frames fixed to it, every joint and force element with an end at the
// body or one of those frames, the carriers on the body, and every interface
// whose wheel body is the body or whose carrier or independent-wheel joint is
// taken, in outline order.
std::vector<ElementReference> ExpectedRemovalOfBody(const VehicleProject& project,
                                                    const std::string& body) {
    const configuration::VehicleDefinition& vehicle = project.vehicle_definition;
    std::vector<std::string> frames{body};
    for (const auto& frame : vehicle.fixed_frames) {
        if (frame.body_name == body) {
            frames.push_back(frame.name);
        }
    }
    std::vector<ElementReference> taken{{ElementKind::kRigidBody, body}};
    for (const auto& frame : vehicle.fixed_frames) {
        if (frame.body_name == body) {
            taken.push_back({ElementKind::kFixedFrame, frame.name});
        }
    }
    std::vector<std::string> taken_joints;
    const auto take_joints = [&](ElementKind kind, const auto& joints) {
        for (const auto& joint : joints) {
            if (AmongNames(frames, joint.parent_frame_name) ||
                AmongNames(frames, joint.child_frame_name)) {
                taken.push_back({kind, joint.name});
                taken_joints.push_back(joint.name);
            }
        }
    };
    take_joints(ElementKind::kRevoluteJoint, vehicle.revolute_joints);
    take_joints(ElementKind::kBallRpyJoint, vehicle.ball_rpy_joints);
    take_joints(ElementKind::kWeldJoint, vehicle.weld_joints);
    const auto take_force_elements = [&](ElementKind kind, const auto& elements) {
        for (const auto& element : elements) {
            if (AmongNames(frames, element.reference_frame_name) ||
                AmongNames(frames, element.opposite_frame_name)) {
                taken.push_back({kind, element.name});
            }
        }
    };
    take_force_elements(ElementKind::kTranslationalSpringDamper,
                        vehicle.force_elements.translational_spring_dampers);
    take_force_elements(ElementKind::kRollSpringDamperCouple,
                        vehicle.force_elements.roll_spring_damper_couples);
    take_force_elements(ElementKind::kSeriesSpringViscousDamper,
                        vehicle.force_elements.series_spring_viscous_dampers);
    take_force_elements(ElementKind::kPointToPointSeriesSpringBilinearDamper,
                        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers);
    take_force_elements(ElementKind::kSaturatedPiecewiseLinearDamper,
                        vehicle.force_elements.saturated_piecewise_linear_dampers);
    take_force_elements(ElementKind::kReferenceFrameLinearBushing,
                        vehicle.force_elements.reference_frame_linear_bushings);
    take_force_elements(ElementKind::kPointToPointLinearSpringDamper,
                        vehicle.force_elements.point_to_point_linear_spring_dampers);
    take_force_elements(ElementKind::kPointToPointHystereticSpring,
                        vehicle.force_elements.point_to_point_hysteretic_springs);
    std::vector<std::string> taken_carriers;
    for (const auto& carrier : project.contact_record->definition.declaration.carriers) {
        if (carrier.body_name == body) {
            taken.push_back({ElementKind::kContactCarrier, carrier.carrier_name});
            taken_carriers.push_back(carrier.carrier_name);
        }
    }
    for (const auto& interface : project.contact_record->definition.declaration.interfaces) {
        if (interface.wheel_body_name == body ||
            AmongNames(taken_carriers, interface.carrier_name) ||
            (interface.independent_wheel_revolute_joint_name.has_value() &&
             AmongNames(taken_joints, *interface.independent_wheel_revolute_joint_name))) {
            taken.push_back({ElementKind::kContactInterface, interface.interface_name});
        }
    }
    for (const auto& couple : vehicle.active_torque_couples) {
        if (couple.driven_body_name == body || couple.axis_provider_body_name == body ||
            couple.reaction_body_name == body)
            taken.push_back({ElementKind::kActiveTorqueCouple, couple.channel_name});
    }
    if (project.visual_definition) {
        for (const auto& box : project.visual_definition->boxes) {
            if (box.body_name == body)
                taken.push_back({ElementKind::kVisualBox, box.name});
        }
    }
    return taken;
}

// Removing a body takes exactly what refers to it, as the consequences listed
// beforehand, as one edit, with the initial pose and shape
// name that followed it; undo brings all of it back. `required` must be among
// what goes.
void VerifyRemovingABody(const ReferenceVehicle& reference, const std::string& body_name,
                         const std::vector<ElementReference>& required) {
    const std::string what = reference.definition.vehicle_name + " body '" + body_name + "'";
    VehicleProject opened = PlacedProjectWithContact(reference);
    opened.visual_definition.emplace().boxes.push_back(
        {.name = "body_box", .body_name = body_name});
    VehicleProjectEditingSession session(opened, ORVD_TEST_DATA_ROOT);
    const ElementReference body{ElementKind::kRigidBody, body_name};
    const std::vector<ElementReference> expected = ExpectedRemovalOfBody(opened, body_name);
    Require(std::ranges::all_of(required,
                                [&expected](const ElementReference& element) {
                                    return std::ranges::find(expected, element) != expected.end();
                                }),
            what + " is not referred to by everything this test expects to go with it");

    const auto consequences = RequireAccepted(session.CollectRemovalConsequences(body),
                                              "asking what removing " + what + " takes");
    Require(consequences.removed_elements == expected,
            "the consequences of removing " + what + " are not exactly what refers to it");
    Require(
        SameProject(opened, session.project()) && session.revision() == 0 && !session.can_undo(),
        "asking for the consequences of removing " + what + " changed the session");

    const std::vector<ElementReference> removed =
        RequireAccepted(session.RemoveSubject(body), "removing " + what);
    Require(
        removed == consequences.removed_elements && session.revision() == 1 && session.can_undo(),
        "removing " + what + " did not take what its consequences listed, as one edit");
    std::vector<ElementReference> remaining = Outline(opened);
    std::erase_if(remaining, [&removed](const ElementReference& element) {
        return std::ranges::find(removed, element) != removed.end();
    });
    Require(Outline(session.project()) == remaining,
            "removing " + what + " took other elements than it listed, or left one of them");
    const configuration::VehicleMechanicalTrackStationLayoutDefinition& layout =
        session.project().vehicle_definition.mechanical_track_station_layout;
    Require(std::ranges::find(layout.wheel_pair_station_reference_body_names, body_name) ==
                    layout.wheel_pair_station_reference_body_names.end() &&
                FindInitialPose(session.project(), body_name) == nullptr &&
                session.project().visual_definition->boxes.empty(),
            "removing " + what + " left its initial pose or visual part");

    session.Undo();
    Require(SameProject(opened, session.project()),
            "undoing the removal of " + what + " did not restore the opened project");
}

// An IRW wheel body goes with its revolute joint and contact interface; a
// GZ18 wheelset with its frames, the axlebox carrier pivots on those frames,
// its contact carrier and its interfaces. The car body of either vehicle,
// which nothing singles out, goes with its frames and the welds holding bodies
// at them.
void VerifyRemovingBodies(const ReferenceVehicle& gz18, const ReferenceVehicle& irw) {
    const configuration::VehicleContactInterfaceDeclaration& irw_interface =
        irw.contact_record.declaration.interfaces.front();
    VerifyRemovingABody(
        irw, irw_interface.wheel_body_name,
        {{ElementKind::kContactInterface, irw_interface.interface_name},
         {ElementKind::kRevoluteJoint, *irw_interface.independent_wheel_revolute_joint_name}});
    const configuration::VehicleContactCarrierDeclaration& gz18_carrier =
        gz18.contact_record.declaration.carriers.front();
    const configuration::VehicleRevoluteJointDefinition& pivot =
        gz18.definition.revolute_joints.front();
    Require(Named(gz18.definition.fixed_frames, pivot.parent_frame_name).body_name ==
                gz18_carrier.body_name,
            "GZ18's first revolute joint no longer hangs from a frame on its first wheelset");
    VerifyRemovingABody(gz18, gz18_carrier.body_name,
                        {{ElementKind::kFixedFrame, pivot.parent_frame_name},
                         {ElementKind::kRevoluteJoint, pivot.name},
                         {ElementKind::kContactCarrier, gz18_carrier.carrier_name}});
    for (const ReferenceVehicle* const vehicle : {&gz18, &irw}) {
        const configuration::VehicleWeldJointDefinition& weld =
            vehicle->definition.weld_joints.front();
        Require(
            Named(vehicle->definition.fixed_frames, weld.parent_frame_name).body_name == "carbody",
            vehicle->definition.vehicle_name +
                "'s first weld no longer holds a body at a frame on the car body");
        VerifyRemovingABody(*vehicle, "carbody",
                            {{ElementKind::kFixedFrame, weld.parent_frame_name},
                             {ElementKind::kWeldJoint, weld.name}});
    }
}

void VerifyRemovingLastContactCarrier(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const auto& carriers = gz18.contact_record.declaration.carriers;
    for (std::size_t index = 0; index + 1 < carriers.size(); ++index) {
        const ElementReference carrier{ElementKind::kContactCarrier, carriers[index].carrier_name};
        RequireAccepted(session.RemoveSubject(carrier), "remove a carrier before the last one");
    }
    const ElementReference last{ElementKind::kContactCarrier, carriers.back().carrier_name};
    const VehicleProject before = session.project();
    const auto revision = session.revision();
    Require(!before.vehicle_definition.mechanical_track_station_layout
                 .wheel_pair_station_reference_body_names.empty(),
            "the fixture must exercise a mechanical station list shadowed by the declaration");
    const auto impact = RequireAccepted(session.CollectRemovalConsequences(last),
                                        "preview removal of the last carrier");
    Require(session.revision() == revision && SameProject(before, session.project()),
            "previewing the last carrier removal changed the project");
    Require(RequireAccepted(session.RemoveSubject(last), "remove the last carrier") ==
                impact.removed_elements && session.revision() == revision + 1,
            "removing the last carrier must commit the confirmed effects in one edit");

    const VehicleProject after = session.project();
    const auto settings = vehicle_project::RootContactSettings(after);
    Require(!RootContactDeclaration(after) && settings &&
                Same(settings->wheel, before.contact_record->definition.wheel) &&
                Same(settings->computation, before.contact_record->definition.computation),
            "removing the last carrier must remove the declaration and keep shared settings");
    Require(after.vehicle_definition.mechanical_track_station_layout
                .wheel_pair_station_reference_body_names.empty() &&
                after.initial_state.contact_carriers.empty() &&
                Same(before.vehicle_definition.rigid_bodies, after.vehicle_definition.rigid_bodies),
            "removing the last carrier must clear its station list and target loads while keeping the bodies");
    session.Undo();
    Require(SameProject(before, session.project()), "one undo must restore the declaration and station list");
    session.Redo();
    Require(SameProject(after, session.project()), "one redo must clear the declaration and station list again");
}

void VerifyRemovingLastInstanceContactCarrier(const ReferenceVehicle& gz18) {
    VehicleProject project = PlacedProjectWithContact(gz18);
    const auto car = ProjectModel(project);
    project.subsystems = {{"first", car}, {"second", car}};
    VehicleProjectEditingSession session(project, ORVD_TEST_DATA_ROOT);
    for (const auto& carrier : car.wheel_rail_contact_declaration->carriers) {
        const ElementReference element{ElementKind::kContactCarrier, "first/" + carrier.carrier_name};
        RequireAccepted(session.RemoveSubject(element), "remove an instance's carrier");
    }
    const auto& edited = session.project();
    const auto& first = SubsystemInstanceAt(edited.subsystems, "first").model;
    const auto& second = SubsystemInstanceAt(edited.subsystems, "second").model;
    Require(!first.wheel_rail_contact_declaration &&
                first.vehicle_definition.mechanical_track_station_layout
                    .wheel_pair_station_reference_body_names.empty() &&
                first.initial_state && first.initial_state->contact_carriers.empty(),
            "removing the last instance carrier must clear its local declaration and station list");
    Require(SameProject(project, edited) && second.wheel_rail_contact_declaration &&
                Same(*car.wheel_rail_contact_declaration, *second.wheel_rail_contact_declaration) &&
                Same(car.vehicle_definition, second.vehicle_definition),
            "removing an instance's carriers must keep the root and sibling unchanged");
}

void VerifyRemovingWithIncompleteContact(const ReferenceVehicle& gz18) {
    VehicleProject project = PlacedProjectWithContact(gz18);
    const auto& interface = gz18.contact_record.declaration.interfaces.front();
    const ElementReference interface_element{ElementKind::kContactInterface, interface.interface_name};
    VehicleProjectEditingSession missing_side(project, ORVD_TEST_DATA_ROOT);
    RequireAccepted(missing_side.RemoveSubject(interface_element), "remove one side of a carrier");
    editing_verification::RequireCheckRefusal(
        missing_side.CheckMechanics(), "requires one left and one right interface",
        ElementReference{ElementKind::kContactCarrier, interface.carrier_name});

    project.contact_record->definition.declaration = {};
    project.initial_state.contact_carriers.clear();
    VehicleProjectEditingSession empty(project, ORVD_TEST_DATA_ROOT);
    const ElementReference damper{
        ElementKind::kTranslationalSpringDamper,
        gz18.definition.force_elements.translational_spring_dampers.front().name};
    RequireAccepted(empty.RemoveSubject(damper), "remove a damper beside an already empty declaration");
    editing_verification::RequireCheckRefusal(
        empty.CheckMechanics(), "at least one carrier with left and right interfaces is required", std::nullopt);

    project.contact_record->definition.declaration.interfaces.push_back(interface);
    VehicleProjectEditingSession orphan(std::move(project), ORVD_TEST_DATA_ROOT);
    RequireAccepted(orphan.RemoveSubject(interface_element), "remove the last orphan interface");
    Require(!RootContactDeclaration(orphan.project()),
            "removing the last orphan interface must remove the declaration it emptied");
}

// Group memberships follow their elements by kind: renaming GZ18's first
// wheelset body renames its membership but not that of its contact carrier of
// the same name, and removing a frame drops its membership and keeps the
// groups.
void VerifyGroupsFollowElements(const ReferenceVehicle& gz18) {
    const configuration::VehicleContactCarrierDeclaration& carrier =
        gz18.contact_record.declaration.carriers.front();
    const ElementReference body{ElementKind::kRigidBody, carrier.body_name};
    const ElementReference carrier_element{ElementKind::kContactCarrier, carrier.carrier_name};
    const ElementReference frame{ElementKind::kFixedFrame,
                                 gz18.definition.fixed_frames.front().name};
    VehicleProject project = PlacedProjectWithContact(gz18);
    project.element_groups = {{.name = "running gear",
                               .members = {carrier_element, frame},
                               .subgroups = {{.name = "wheelset", .members = {body}}}}};
    VehicleProjectEditingSession session(project, ORVD_TEST_DATA_ROOT);

    const auto renamed = std::get<ElementReference>(RequireAccepted(
        session.SetSubjectProperty(body, "name", ElementOwnName{body.name + "_renamed"}),
        "renaming a grouped body"));
    std::vector<vehicle_project::ElementGroup> expected = project.element_groups;
    expected.front().subgroups.front().members = {renamed};
    Require(vehicle_project_comparison::SameGroups(expected, session.project().element_groups),
            "the renamed body's membership did not follow it, or its carrier's did");

    RequireAccepted(session.RemoveSubject(frame), "removing a grouped frame");
    expected.front().members = {carrier_element};
    Require(vehicle_project_comparison::SameGroups(expected, session.project().element_groups),
            "removing a grouped frame did not drop exactly its membership");
    vehicle_project::RequireVehicleProjectInvariants(session.project());
}

// --- Renaming ----------------------------------------------------------------

// The definition with `old_name` substituted by `new_name` wherever a body is
// referred to: the body's own record, the frames fixed to it, joint and force
// element ends, and the station layout's offset entries and wheel-pair list.
void SubstituteBodyName(configuration::VehicleDefinition& vehicle, const std::string& old_name,
                        const std::string& new_name) {
    const auto substitute = [&old_name, &new_name](std::string& name) {
        if (name == old_name) {
            name = new_name;
        }
    };
    for (auto& body : vehicle.rigid_bodies) {
        substitute(body.name);
    }
    for (auto& frame : vehicle.fixed_frames) {
        substitute(frame.body_name);
    }
    const auto substitute_ends = [&substitute](auto& joints_or_force_elements) {
        for (auto& element : joints_or_force_elements) {
            if constexpr (requires { element.parent_frame_name; }) {
                substitute(element.parent_frame_name);
                substitute(element.child_frame_name);
            } else {
                substitute(element.reference_frame_name);
                substitute(element.opposite_frame_name);
            }
        }
    };
    substitute_ends(vehicle.revolute_joints);
    substitute_ends(vehicle.ball_rpy_joints);
    substitute_ends(vehicle.weld_joints);
    substitute_ends(vehicle.force_elements.translational_spring_dampers);
    substitute_ends(vehicle.force_elements.roll_spring_damper_couples);
    substitute_ends(vehicle.force_elements.series_spring_viscous_dampers);
    substitute_ends(vehicle.force_elements.point_to_point_series_spring_bilinear_dampers);
    substitute_ends(vehicle.force_elements.saturated_piecewise_linear_dampers);
    substitute_ends(vehicle.force_elements.reference_frame_linear_bushings);
    substitute_ends(vehicle.force_elements.point_to_point_linear_spring_dampers);
    substitute_ends(vehicle.force_elements.point_to_point_hysteretic_springs);
    for (auto& couple : vehicle.active_torque_couples) {
        substitute(couple.axis_provider_body_name);
        substitute(couple.driven_body_name);
        substitute(couple.reaction_body_name);
    }
    auto& layout = vehicle.mechanical_track_station_layout;
    std::ranges::for_each(layout.wheel_pair_station_reference_body_names, substitute);
}

// Renaming GZ18's first wheelset body renames it wherever it is referred to;
// its contact carrier of the same name keeps its own name and names the
// renamed body; its initial pose and visual parts follow.
void VerifyRenamingARigidBody(const ReferenceVehicle& gz18) {
    const configuration::VehicleContactCarrierDeclaration& carrier =
        gz18.contact_record.declaration.carriers.front();
    Require(carrier.carrier_name == carrier.body_name,
            "GZ18's first contact carrier no longer shares its body's name");
    const std::string old_name = carrier.body_name;
    const std::string new_name = old_name + "_renamed";

    VehicleProject opened = PlacedProjectWithContact(gz18);
    opened.visual_definition.emplace().boxes.push_back(
        {.name = "wheel_mark", .body_name = old_name});
    VehicleProjectEditingSession session(opened, ORVD_TEST_DATA_ROOT);

    const auto renamed = std::get<ElementReference>(RequireAccepted(
        session.SetSubjectProperty(ElementReference{ElementKind::kRigidBody, old_name}, "name",
                                   ElementOwnName{new_name}),
        "renaming a GZ18 wheelset body"));
    Require(renamed == ElementReference{ElementKind::kRigidBody, new_name},
            "a rename did not return the renamed body");

    configuration::VehicleDefinition expected = vehicle_project::GenerateVehicleDefinition(opened);
    SubstituteBodyName(expected, old_name, new_name);
    Require(Same(expected, vehicle_project::GenerateVehicleDefinition(session.project())),
            "the renamed project's definition is not the original with the body's name "
            "substituted wherever the body is referred to");
    // The project's own definition too, whose wheel-pair station list the
    // contact carriers stand in for in generation.
    configuration::VehicleDefinition expected_held = opened.vehicle_definition;
    SubstituteBodyName(expected_held, old_name, new_name);
    Require(Same(expected_held, session.project().vehicle_definition),
            "the renamed project holds a definition that still names the body by its old name");
    configuration::VehicleContactRecord expected_contact = gz18.contact_record;
    for (auto& expected_carrier : expected_contact.declaration.carriers) {
        if (expected_carrier.body_name == old_name) {
            expected_carrier.body_name = new_name;
        }
    }
    for (auto& expected_interface : expected_contact.declaration.interfaces) {
        if (expected_interface.wheel_body_name == old_name) {
            expected_interface.wheel_body_name = new_name;
        }
    }
    Require(Same(expected_contact, session.project().contact_record->definition),
            "the renamed body's carrier did not keep its own name while naming the renamed body, "
            "or its interfaces did not follow");

    const vehicle_project::FreeBodyInitialState* const old_pose = FindInitialPose(opened, old_name);
    const vehicle_project::FreeBodyInitialState* const new_pose =
        FindInitialPose(session.project(), new_name);
    Require(old_pose && new_pose && !FindInitialPose(session.project(), old_name),
            "the renamed body's initial state did not follow it");
    auto expected_state = *old_pose;
    expected_state.body_name = new_name;
    Require(*new_pose == expected_state, "renaming the free body changed its initial state");
    auto expected_visual = *opened.visual_definition;
    expected_visual.boxes.front().body_name = new_name;
    Require(session.project().visual_definition == expected_visual,
            "the wheelset's shape did not keep its name while following its owner");
    RequireCheckPasses(session, "GZ18 with a renamed wheelset body");
    const auto& bodies = session.preview()->rigid_bodies;
    Require(
        std::ranges::find(bodies, new_name,
                          &vehicle_project_editing::RigidBodyDrawing::body_name) != bodies.end(),
        "the preview does not draw the renamed wheelset");
}

// GZ18's car body renamed: it is renamed wherever it is referred to, its
// initial pose included, and the check still passes.
void VerifyRenamingTheCarBody(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const std::string new_name = "carbody_renamed";
    RequireAccepted(session.SetSubjectProperty(ElementReference{ElementKind::kRigidBody, "carbody"},
                                               "name", ElementOwnName{new_name}),
                    "renaming GZ18's car body");
    configuration::VehicleDefinition expected = opened.vehicle_definition;
    SubstituteBodyName(expected, "carbody", new_name);
    Require(Same(expected, session.project().vehicle_definition),
            "the project with its car body renamed is not the original with the body's name "
            "substituted wherever the body is referred to");
    RequireCheckPasses(session, "GZ18 with its car body renamed");
}

// --- Refusals ----------------------------------------------------------------

// Each edit the contract refuses is refused by element and property and
// changes neither the project, its history nor its revision.
void VerifyStructuralRefusals(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const configuration::VehicleDefinition& vehicle = gz18.definition;
    const ElementReference suspension{
        ElementKind::kTranslationalSpringDamper,
        vehicle.force_elements.translational_spring_dampers.front().name};
    // One accepted edit first, so that the history holds a step a refusal
    // could disturb.
    RequireAccepted(session.SetSubjectProperty(suspension, "damping_newton_seconds_per_meter",
                                               Eigen::Vector3d(1.0e3, 2.0e3, 3.0e4)),
                    "a GZ18 damping edit");
    const VehicleProject before = session.project();
    const std::uint64_t revision = session.revision();
    const auto require_refused = [&](const auto& outcome, const ElementReference& element,
                                     const std::optional<std::string>& property_name,
                                     const std::string& what) {
        RequireRefused(outcome, element, property_name, session, before, revision, true, what);
    };

    require_refused(session.SetSubjectProperty(suspension, "reference_frame_name",
                                               ReferencedElementName{"absent_frame"}),
                    suspension, "reference_frame_name",
                    "a force element end set to a frame that does not exist");
    const ElementReference frame{ElementKind::kFixedFrame, vehicle.fixed_frames.front().name};
    require_refused(
        session.SetSubjectProperty(frame, "body_name",
                                   ReferencedElementName{vehicle.revolute_joints.front().name}),
        frame, "body_name", "a fixed frame pointed at a joint");
    require_refused(session.SetSubjectProperty(frame, "name",
                                               ElementOwnName{vehicle.rigid_bodies.front().name}),
                    frame, "name", "a frame named like a body");
    const ElementReference weld{ElementKind::kWeldJoint, vehicle.weld_joints.front().name};
    require_refused(session.SetSubjectProperty(
                        weld, "name", ElementOwnName{vehicle.revolute_joints.front().name}),
                    weld, "name", "a weld named like a revolute joint");
    const ElementReference body{ElementKind::kRigidBody, vehicle.rigid_bodies.front().name};
    require_refused(session.SetSubjectProperty(body, "name", ElementOwnName{"world"}), body, "name",
                    "a body named 'world'");
    require_refused(session.SetSubjectProperty(body, "name", ElementOwnName{""}), body, "name",
                    "a body given an empty name");
    const ElementReference new_frame{ElementKind::kFixedFrame, "frame_without_body"};
    require_refused(
        session.AddElement(new_frame.kind, new_frame.name,
                           {{"position_in_body_frame_meters", Eigen::Vector3d::Zero().eval()}}),
        new_frame, "body_name", "a fixed frame created without its body");
    const ElementReference damper{
        ElementKind::kSeriesSpringViscousDamper,
        vehicle.force_elements.series_spring_viscous_dampers.front().name};
    require_refused(session.SetSubjectProperty(damper, "axis", PropertyToken{"diagonal"}), damper,
                    "axis", "an axis outside its choices");
    const ElementReference body_named_like_frame{ElementKind::kRigidBody, frame.name};
    require_refused(session.AddRigidBody(body_named_like_frame.name, {}, FreeInWorldAttachment{}),
                    body_named_like_frame, "name", "a body created under a frame's name");
    const ElementReference named_twice{ElementKind::kRigidBody, "named_twice"};
    require_refused(
        session.AddRigidBody(named_twice.name, {{"name", ElementOwnName{"named_twice"}}},
                             FreeInWorldAttachment{}),
        named_twice, "name", "a body created with its own name among its properties");
}

// A contact element needs the contact record its kind belongs to.
void VerifyContactElementNeedsContactRecord(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProject(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject before = session.project();
    const ElementReference carrier{ElementKind::kContactCarrier, "carrier_without_record"};
    RequireRefused(session.AddElement(carrier.kind, carrier.name,
                                      {{"body_name", ReferencedElementName{"carbody"}}}),
                   carrier, std::nullopt, session, before, 0, false,
                   "a contact carrier created in a project without a contact record");
}

// --- Building ----------------------------------------------------------------

// Only through edits, GZ18's front bogie gets a third axle, ahead of its
// leading one by the spacing of its two axles: a free wheelset body copying
// the leading one, two frames on it, two frames on the bogie frame, the two
// primary suspensions between them, a contact carrier and its two interfaces.
// The check passes and the preview draws two more wheels.
void VerifyBuildingAThirdAxle(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject& project = session.project();
    const configuration::VehicleDefinition& vehicle = gz18.definition;
    RequireCheckPasses(session, "GZ18 as opened");
    const std::size_t opened_wheel_count = session.preview()->wheels.size();

    const std::string leading_name = "front_leading_wheelset";
    const configuration::VehicleRigidBodyDefinition& leading =
        Named(vehicle.rigid_bodies, leading_name);
    const double leading_station = FindInitialPose(project, leading_name)->position_meters.x();
    const double axle_spacing =
        leading_station - FindInitialPose(project, "front_trailing_wheelset")->position_meters.x();
    const vehicle_project::FreeBodyInitialState& leading_pose =
        *FindInitialPose(project, leading_name);
    const std::string wheelset = "front_third_wheelset";
    RequireAccepted(
        session.AddRigidBody(
            wheelset,
            {{"mass_kilograms", leading.mass_kilograms},
             {"center_of_mass_in_body_frame_meters", leading.center_of_mass_in_body_frame_meters},
             {"inertia_moments_about_center_of_mass_kilogram_square_meters",
              leading.inertia_moments_about_center_of_mass_kilogram_square_meters},
             {"inertia_products_about_center_of_mass_kilogram_square_meters",
              leading.inertia_products_about_center_of_mass_kilogram_square_meters},
             {"initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_"
              "per_second",
              leading_pose
                  .body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second},
             {"initial_state.position_meters",
              Eigen::Vector3d(leading_station + axle_spacing, leading_pose.position_meters.y(),
                              leading_pose.position_meters.z())}},
            FreeInWorldAttachment{}),
        "adding the third wheelset body");

    for (const std::string side : {"left", "right"}) {
        const std::string leading_side = "front_leading_" + side;
        const std::string third_side = "front_third_" + side;
        const configuration::VehicleFixedFrameDefinition& wheelset_side = Named(
            vehicle.fixed_frames, leading_side + "_axlebox_carrier_pivot_wheelset_side_attachment");
        const configuration::VehicleFixedFrameDefinition& bogie_side =
            Named(vehicle.fixed_frames, leading_side + "_primary_suspension_bogie_side_attachment");
        const configuration::VehicleTranslationalSpringDamperDefinition& suspension =
            Named(vehicle.force_elements.translational_spring_dampers,
                  leading_side + "_primary_suspension");
        const std::string wheelset_frame =
            third_side + "_primary_suspension_wheelset_side_attachment";
        const std::string bogie_frame = third_side + "_primary_suspension_bogie_side_attachment";
        RequireAccepted(session.AddElement(ElementKind::kFixedFrame, wheelset_frame,
                                           {{"body_name", ReferencedElementName{wheelset}},
                                            {"position_in_body_frame_meters",
                                             wheelset_side.position_in_body_frame_meters}}),
                        "adding a frame on the third wheelset");
        RequireAccepted(
            session.AddElement(ElementKind::kFixedFrame, bogie_frame,
                               {{"body_name", ReferencedElementName{bogie_side.body_name}},
                                {"position_in_body_frame_meters",
                                 Eigen::Vector3d(bogie_side.position_in_body_frame_meters +
                                                 Eigen::Vector3d(axle_spacing, 0.0, 0.0))}}),
            "adding a bogie-side frame for the third axle");
        RequireAccepted(
            session.AddElement(
                ElementKind::kTranslationalSpringDamper, third_side + "_primary_suspension",
                {{"reference_frame_name", ReferencedElementName{bogie_frame}},
                 {"opposite_frame_name", ReferencedElementName{wheelset_frame}},
                 {"stiffness_newtons_per_meter", suspension.parameters.stiffness_newtons_per_meter},
                 {"damping_newton_seconds_per_meter",
                  suspension.parameters.damping_newton_seconds_per_meter}}),
            "adding a primary suspension of the third axle");
    }

    const auto& supports = gz18.startup_state.wheel_pair_target_support_forces;
    const auto& leading_support = *std::ranges::find(
        supports, leading_name,
        &configuration::WheelPairTargetSupportForces::station_reference_body_name);
    RequireAccepted(session.AddElement(ElementKind::kContactCarrier, wheelset,
                                       {{"body_name", ReferencedElementName{wheelset}},
                                        {"initial_state.left_support_force_newtons",
                                         leading_support.left_support_force_newtons},
                                        {"initial_state.right_support_force_newtons",
                                         leading_support.right_support_force_newtons}}),
                    "adding the third axle's contact carrier");
    // Each interface is named after its carrier and its side, as GZ18's are.
    for (const std::string side : {"left", "right"}) {
        RequireAccepted(session.AddElement(ElementKind::kContactInterface, wheelset + "." + side,
                                           {{"carrier_name", ReferencedElementName{wheelset}},
                                            {"wheel_body_name", ReferencedElementName{wheelset}},
                                            {"side", PropertyToken{side}}}),
                        "adding a contact interface of the third axle");
    }

    RequireCheckPasses(session, "GZ18 with a third axle on its front bogie");
    const VehicleProjectPreview& preview = *session.preview();
    Require(preview.wheels.size() == opened_wheel_count + 2,
            "the preview does not draw exactly two more wheels for the third axle");
    for (const std::string side : {"left", "right"}) {
        Require(std::ranges::find(preview.wheels, wheelset + "." + side,
                                  &vehicle_project_editing::WheelDrawing::interface_name) !=
                    preview.wheels.end(),
                "the third axle's " + side + " wheel is not drawn");
    }
}

// --- References and curves ---------------------------------------------------

// An interface's optional independent-wheel joint is set, which the check
// then judges, and cleared again, which restores the opened project.
void VerifyOptionalReference(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const ElementReference interface{
        ElementKind::kContactInterface,
        gz18.contact_record.declaration.interfaces.front().interface_name};
    const std::string joint = gz18.definition.revolute_joints.front().name;
    RequireAccepted(session.SetSubjectProperty(interface, "independent_wheel_revolute_joint_name",
                                               ReferencedElementName{joint}),
                    "naming an independent-wheel joint for a GZ18 interface");
    Require(session.project()
                    .contact_record->definition.declaration.interfaces.front()
                    .independent_wheel_revolute_joint_name == joint,
            "the interface does not name the joint it was given");
    Require(!session.CheckMechanics().refusals.empty(),
            "the check accepted a rigid wheelset's interface naming an independent-wheel joint");
    RequireAccepted(session.SetSubjectProperty(interface, "independent_wheel_revolute_joint_name",
                                               ReferencedElementName{std::nullopt}),
                    "clearing the interface's independent-wheel joint");
    Require(SameProject(opened, session.project()),
            "clearing the joint did not restore the opened project");
    RequireCheckPasses(session, "GZ18 with the joint cleared again");
}

// A new saturated piecewise-linear damper has neither a direction nor a curve. The check
// refuses both, and passes with those of an existing yaw damper.
void VerifyCurve(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const configuration::VehicleSaturatedPiecewiseLinearDamperDefinition& beside =
        gz18.definition.force_elements.saturated_piecewise_linear_dampers.front();
    const ElementReference damper{ElementKind::kSaturatedPiecewiseLinearDamper,
                                  beside.name + "_parallel"};
    RequireAccepted(
        session.AddElement(
            damper.kind, damper.name,
            {{"reference_frame_name", ReferencedElementName{beside.reference_frame_name}},
             {"opposite_frame_name", ReferencedElementName{beside.opposite_frame_name}}}),
        "adding a saturated piecewise-linear damper");
    Require(
        Named(
            session.project().vehicle_definition.force_elements.saturated_piecewise_linear_dampers,
            damper.name)
            .parameters.curve.empty(),
        "a new saturated piecewise-linear damper does not start with an empty curve");
    editing_verification::RequireCheckRefusal(session.CheckMechanics(), "states an axis ''", damper);
    RequireAccepted(session.SetSubjectProperty(damper, "axis", PropertyToken{beside.axis}),
                    "choosing the new damper's direction");
    const MechanicalCheckReport refused = session.CheckMechanics();
    editing_verification::RequireCheckRefusal(refused, "needs at least two curve points", damper);
    RequireAccepted(session.SetSubjectProperty(damper, "curve", beside.parameters.curve),
                    "setting the new damper's curve");
    RequireCheckPasses(session, "GZ18 with a new damper and its curve");
}

// --- Repairing and shapes ----------------------------------------------------

// GZ18 opened with IRW's contact record, whose carriers and interfaces name
// bodies GZ18 does not have, is edited one step at a time: an edit is judged
// only by the references it gives.
void VerifyRepairingAMismatchedContactRecord(const ReferenceVehicle& gz18,
                                             const ReferenceVehicle& irw) {
    VehicleProject project = PlacedProject(gz18);
    project.contact_record.emplace(irw.contact_record);
    project.initial_state.contact_carriers =
        PlacedProjectWithContact(irw).initial_state.contact_carriers;
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    Require(!session.CheckMechanics().refusals.empty(),
            "GZ18 with IRW's contact record passed the check");

    const ElementReference suspension{
        ElementKind::kTranslationalSpringDamper,
        gz18.definition.force_elements.translational_spring_dampers.front().name};
    RequireAccepted(session.SetSubjectProperty(suspension, "damping_newton_seconds_per_meter",
                                               Eigen::Vector3d(1.0e3, 2.0e3, 3.0e4)),
                    "a damping edit beside a mismatched contact record");
    const configuration::VehicleContactCarrierDeclaration& irw_carrier =
        irw.contact_record.declaration.carriers.front();
    const ElementReference carrier{ElementKind::kContactCarrier, irw_carrier.carrier_name};
    RequireAccepted(
        session.SetSubjectProperty(
            carrier, "body_name",
            ReferencedElementName{gz18.contact_record.declaration.carriers.front().body_name}),
        "pointing a mismatched carrier at a GZ18 wheelset");
    const ElementReference interface{
        ElementKind::kContactInterface,
        irw.contact_record.declaration.interfaces.back().interface_name};
    RequireAccepted(session.SetSubjectProperty(interface, "interface_name",
                                               ElementOwnName{interface.name + "_renamed"}),
                    "renaming an interface whose wheel body GZ18 does not have");
    const std::vector<ElementReference> removed =
        RequireAccepted(session.RemoveSubject(carrier), "removing the repointed carrier");
    Require(
        std::ranges::count(removed, ElementKind::kContactInterface, &ElementReference::kind) ==
            std::ranges::count(irw.contact_record.declaration.interfaces, irw_carrier.carrier_name,
                               &configuration::VehicleContactInterfaceDeclaration::carrier_name),
        "removing a carrier did not take exactly its interfaces");
    Require(!session.CheckMechanics().refusals.empty(),
            "the check stopped reporting the contact record's remaining mismatches");
}

void VerifyDefaultBodyGeometry(const ReferenceVehicle& gz18) {
    VehicleProject project = PlacedProjectWithContact(gz18);
    auto& visual = project.visual_definition.emplace();
    const ElementReference sphere{ElementKind::kVisualSphere, "cargo_cube"};
    visual.spheres.push_back({.name = sphere.name, .body_name = "carbody", .radius_meters = 0.2});
    visual.axes.push_back({.name = "body_axes", .body_name = "carbody", .part_order = 1});
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    RequireAccepted(session.AddRigidBody("cargo", {}, FreeInWorldAttachment{}), "creating cargo");
    RequireAccepted(
        session.AddRigidBody("payload", {{"mass_kilograms", 3.0}}, FreeInWorldAttachment{}),
        "creating a body with an explicit mass");
    const VehicleProject created = session.project();
    const auto& payload = Named(created.vehicle_definition.rigid_bodies, "payload");
    Require(payload.mass_kilograms == 3.0 &&
                payload.inertia_moments_about_center_of_mass_kilogram_square_meters ==
                    Eigen::Vector3d::Constant(1.0 / 6.0),
            "a supplied mass must keep the default inertia when none is given");
    const auto& body = Named(created.vehicle_definition.rigid_bodies, "cargo");
    Require(body.mass_kilograms == 1.0 && body.center_of_mass_in_body_frame_meters.isZero() &&
                body.inertia_moments_about_center_of_mass_kilogram_square_meters ==
                    Eigen::Vector3d::Constant(1.0 / 6.0) &&
                body.inertia_products_about_center_of_mass_kilogram_square_meters.isZero(),
            "a name-only body does not have the mass and inertia of the unit cube");
    const auto& cube = Named(created.visual_definition->boxes, "cargo_cube_2");
    Require(cube.body_name == "cargo" && cube.size_meters == Eigen::Vector3d::Ones() &&
                cube.center_in_body_frame_meters.isZero() &&
                cube.corner_radius_meters.value_or(0.0) == 0.0 && cube.appearance == "structure",
            "wrong default cube");
    RequireCheckPasses(session, "GZ18 with a name-only body");

    RequireAccepted(session.RemoveSubject(sphere), "removing the last solid beside a set of axes");
    Require(
        Named(session.project().visual_definition->boxes, "carbody_cube").body_name == "carbody",
        "removing the last solid did not restore the owner's cube");
    session.Undo();
    Require(SameProject(created, session.project()), "undo did not restore the original sphere");

    RequireAccepted(session.SetSubjectProperty(sphere, "body_name", ReferencedElementName{"cargo"}),
                    "moving the sole solid to cargo");
    const auto moved = *session.project().visual_definition;
    Require(Named(moved.spheres, sphere.name).body_name == "cargo" &&
                Named(moved.boxes, "carbody_cube").body_name == "carbody",
            "moving the last solid failed to restore the original owner's cube");
    RequireAccepted(session.RemoveSubject(sphere), "removing one of two cargo shapes");
    Require(session.project().visual_definition->boxes == moved.boxes,
            "removing an extra shape changed the remaining cubes");
}

// Every axis token is one the check accepts.
void VerifyAxisTokensPassTheCheck(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const ElementReference damper{
        ElementKind::kSeriesSpringViscousDamper,
        gz18.definition.force_elements.series_spring_viscous_dampers.front().name};
    const auto axis = vehicle_project_editing::DescribeElementProperty(damper.kind, "axis");
    Require(axis.has_value() && !(*axis)->choices.empty(), "the damper's axis states no choices");
    for (const std::string_view token : (*axis)->choices) {
        RequireAccepted(
            session.SetSubjectProperty(damper, "axis", PropertyToken{std::string(token)}),
            "setting the axis '" + std::string(token) + "'");
        RequireCheckPasses(session,
                           "GZ18 with its lateral damper along '" + std::string(token) + "'");
    }
}

VehicleProject NestedTrain() {
    vehicle_project::SubsystemDefinition leaf;
    leaf.vehicle_definition.rigid_bodies.push_back({.name = "body"});
    leaf.vehicle_definition.fixed_frames.push_back({.name = "mount.end", .body_name = "body"});
    leaf.visual_definition.emplace();
    leaf.visual_definition->spheres.push_back({.name = "ball", .body_name = "body", .radius_meters = 0.5});
    vehicle_project::SubsystemDefinition parent;
    parent.subsystems = {{"car_2", leaf}, {"car_20", leaf}};
    parent.vehicle_definition.force_elements.point_to_point_hysteretic_springs.push_back({
        .name = "link", .reference_frame_name = "car_2/mount.end", .opposite_frame_name = "car_20/mount.end"});
    VehicleProject root{.vehicle_definition = {}, .simulation = testing::kSimulationSettingsExample};
    root.subsystems = {{"train", parent}};
    root.vehicle_definition.force_elements.point_to_point_hysteretic_springs.push_back({
        .name = "link", .reference_frame_name = "train/car_2/mount.end",
        .opposite_frame_name = "train/car_20/mount.end"});
    return root;
}

void VerifyNestedRename() {
    auto root = NestedTrain();
    auto& car = SubsystemInstanceAt(root.subsystems, "train/car_2").model;
    const ElementReference body{ElementKind::kRigidBody, "body"};
    const ElementReference carrier{ElementKind::kContactCarrier, "body"};
    car.vehicle_definition.angle_driven_frames.push_back(
        {.name = "heading", .parent_frame_name = "body", .angle_channel_name = "turn"});
    car.vehicle_definition.rigid_bodies.push_back({.name = "wheel"});
    car.vehicle_definition.rigid_bodies.push_back({.name = "base"});
    car.vehicle_definition.active_torque_couples.push_back(
        {.channel_name = "drive", .axis_provider_body_name = "body", .driven_body_name = "wheel",
         .reaction_body_name = "base"});
    car.vehicle_definition.tyre_road_contacts.push_back({.name = "tyre", .wheel_body_name = "body",
        .parameters = {}, .longitudinal_friction = 1.0, .lateral_friction = 1.0});
    car.wheel_rail_contact_declaration.emplace().carriers.push_back({.carrier_name = "body", .body_name = "body"});
    car.initial_state.emplace().free_bodies.push_back({.body_name = "body"});
    car.element_groups.push_back({.name = "members", .members = {body, carrier}});
    VehicleProjectEditingSession session(std::move(root), {});
    const auto require_endpoints = [&](const std::string& left) {
        const auto& project = session.project();
        const auto& train = project.subsystems.front().model;
        const auto& parent_link =
            train.vehicle_definition.force_elements.point_to_point_hysteretic_springs.front();
        const auto& root_link =
            project.vehicle_definition.force_elements.point_to_point_hysteretic_springs.front();
        Require(parent_link.reference_frame_name == left &&
                    root_link.reference_frame_name == "train/" + left &&
                    parent_link.opposite_frame_name == "car_20/mount.end" &&
                    root_link.opposite_frame_name == "train/car_20/mount.end",
                "update each ancestor in its own address space and keep the sibling endpoint");
    };
    RequireAccepted(session.SetSubjectProperty(
        ElementReference{ElementKind::kFixedFrame, "train/car_2/mount.end"}, "name",
        ElementOwnName{"mount.new"}), "rename the nested marker");
    require_endpoints("car_2/mount.new");
    const vehicle_project_editing::InstanceSubject original{"train/car_2"};
    const vehicle_project_editing::InstanceSubject renamed{"train/middle.car"};
    Require(!session.SetSubjectProperty(original, "vehicle_name", ElementOwnName{"middle.car"}),
            "only the instance name field renames the instance");
    Require(RequireAccepted(session.SetSubjectProperty(original, "name", ElementOwnName{"middle.car"}),
                            "rename the nested instance") == vehicle_project_editing::PropertySubject{renamed},
            "the new instance name has its complete address");
    require_endpoints("middle.car/mount.new");
    session.Undo();
    require_endpoints("car_2/mount.new");
    session.Undo();
    require_endpoints("car_2/mount.end");

    RequireAccepted(session.SetSubjectProperty(ElementReference{body.kind, "train/car_2/body"},
                                              "name", ElementOwnName{"body.new"}), "rename the nested body");
    const auto& edited = SubsystemInstanceAt(session.project().subsystems, "train/car_2").model;
    const auto& declared = edited.wheel_rail_contact_declaration->carriers.front();
    Require(declared.body_name == "body.new" && declared.carrier_name == "body" &&
                edited.vehicle_definition.fixed_frames.front().body_name == "body.new" &&
                edited.vehicle_definition.angle_driven_frames.front().parent_frame_name == "body.new" &&
                edited.vehicle_definition.active_torque_couples.front().axis_provider_body_name == "body.new" &&
                edited.vehicle_definition.tyre_road_contacts.front().wheel_body_name == "body.new" &&
                edited.initial_state->free_bodies.front().body_name == "body.new" &&
                edited.visual_definition->spheres.front().body_name == "body.new" &&
                edited.element_groups.front().members ==
                    std::vector{ElementReference{body.kind, "body.new"}, carrier},
            "local records follow the body by kind while the same-named carrier keeps its identity");
}

void VerifyNestedRemoval() {
    VehicleProjectEditingSession session(NestedTrain(), {});
    const ElementReference shape{ElementKind::kVisualSphere, "train/car_2/ball"};
    Require(session.CollectRemovalConsequences(shape)->note.has_value(), "preview the new default cube");
    RequireAccepted(session.RemoveSubject(shape), "remove the leaf's last shape");
    Require(SubsystemInstanceAt(session.project().subsystems, "train/car_2").model
                .visual_definition->boxes.front().body_name == "body",
            "restore the cube in the shape's own model");
    session.Undo();
    const vehicle_project_editing::InstanceSubject instance{"train/car_2"};
    const ElementReference marker{ElementKind::kFixedFrame, "train/car_2/mount.end"};
    const ElementReference root_link{ElementKind::kPointToPointHystereticSpring, "link"};
    const ElementReference parent_link{root_link.kind, "train/link"};
    const auto removed_with = [&](const auto& subject) {
        return RequireAccepted(session.CollectRemovalConsequences(subject), "preview removal").removed_elements;
    };
    Require(removed_with(instance) == std::vector{root_link, parent_link},
            "instance removal must list connections in both ancestor models");
    Require(removed_with(marker) == std::vector{marker, root_link, parent_link},
            "marker removal must list the actual frame and its connections at both levels");

    // Editing after inspecting the impact gives the next removal a new dependency set.
    RequireAccepted(session.SetSubjectProperty(root_link, "reference_frame_name",
                                              ReferencedElementName{"train/car_20/mount.end"}),
                    "move the root connection to the sibling");
    Require(RequireAccepted(session.RemoveSubject(marker), "delete marker") ==
                std::vector{marker, parent_link},
            "the root connection no longer depends on the removed marker");
    const auto has_marker = [&](const std::string& path) {
        return ContainsElement(SubsystemInstanceAt(session.project().subsystems, path).model,
                               {ElementKind::kFixedFrame, "mount.end"});
    };
    Require(!has_marker("train/car_2") && has_marker("train/car_20") &&
                ContainsElement(session.project(), root_link),
            "the sibling marker and reattached root connection must survive");
    session.Undo();
    session.Undo();
    const auto impact = removed_with(instance);
    Require(session.RemoveSubject(instance) == impact && impact == std::vector{root_link, parent_link},
            "instance removal must consume the confirmed list");
    const auto& train = session.project().subsystems.front().model;
    Require(train.subsystems.size() == 1 && train.subsystems.front().name == "car_20" &&
                train.vehicle_definition.force_elements.point_to_point_hysteretic_springs.empty() &&
                !ContainsElement(session.project(), root_link),
            "nested instance and both dependent links must be removed together");
    session.Undo();
    Require(has_marker("train/car_2") && removed_with(instance) == impact,
            "one undo restores the instance with both connections");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 9) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_structural_editing GZ18_VEHICLE "
                     "GZ18_STARTUP_STATE GZ18_CONTACT IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT "
                     "STRAIGHT_TRACK CROSS_SECTION\n");
        return 2;
    }
    try {
        VerifyNestedRename();
        VerifyNestedRemoval();
        const ReferenceVehicle gz18 =
            editing_verification::LoadReferenceVehicle(argv[1], argv[2], argv[3], argv[7], argv[8]);
        const ReferenceVehicle irw =
            editing_verification::LoadReferenceVehicle(argv[4], argv[5], argv[6], argv[7], argv[8]);

        VerifyAddingAForceElement(gz18);
        VerifyTimeValueEdits(gz18);
        VerifyTorqueCoupleEdits(gz18);
        VerifySharedAngleChannels(gz18);
        VerifyTyreParameterEdit(gz18);
        VerifyInitialRecordsFollowEdits(gz18);
        VerifyRemovingBodies(gz18, irw);
        VerifyRemovingLastContactCarrier(gz18);
        VerifyRemovingLastInstanceContactCarrier(gz18);
        VerifyRemovingWithIncompleteContact(gz18);
        VerifyRenamingARigidBody(gz18);
        VerifyRenamingTheCarBody(gz18);
        VerifyGroupsFollowElements(gz18);
        VerifyStructuralRefusals(gz18);
        VerifyContactElementNeedsContactRecord(gz18);
        VerifyBuildingAThirdAxle(gz18);
        VerifyOptionalReference(gz18);
        VerifyCurve(gz18);
        VerifyRepairingAMismatchedContactRecord(gz18, irw);
        VerifyDefaultBodyGeometry(gz18);
        VerifyAxisTokensPassTheCheck(gz18);
        std::puts(
            "vehicle project structural editing: creation, removal, renaming, reconnection, "
            "refusals and a built third axle passed for GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project structural editing: %s\n", error.what());
        return 1;
    }
}
