#include <Eigen/Core>
#include <algorithm>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_project/vehicle_project_comparison.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// Changing how a rigid body is attached, and creating a rigid body with its
// attachment, through the editing session on the bundled vehicles; each
// accepted change is one edit, which one undo takes back whole, and each
// refused one names the body, or the joint and its property at fault, and
// changes nothing. A free body takes a joint, losing its independent initial
// pose. The joint's child end is on that body, including when it is the car body;
// a joint held on the body's own branch and a joint whose end on the body is
// elsewhere are refused. A hanging body becomes free, its joint
// removed and the records of a free body added, unless another element names
// the joint, as an IRW contact interface names its wheel's pivot; it takes
// a joint of another kind under the same name, and another joint in place of
// its own, which what named the old one then names, unless that cannot name
// the new kind. An unattached body becomes free and takes a joint; a
// conflicting body does neither. A rigid body is created free with its
// initial pose, or with a joint, in one edit; a joint name
// taken already, a body end given, an initial position for a body created with a
// joint, a rigid body or a joint created through AddElement are refused.
// Hanging a free bogie frame on the car body, making an axlebox carrier free
// and creating a body with a joint each leave GZ18 passing its check.

namespace {

using namespace orvd;
using editing_verification::FindInitialPose;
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
using vehicle_project_editing::FreeInWorldAttachment;
using vehicle_project_editing::JointAttachment;
using vehicle_project_editing::PropertyValuesByName;
using vehicle_project_editing::ReadRigidBodyAttachment;
using vehicle_project_editing::ReferencedElementName;
using vehicle_project_editing::RigidBodyAttachment;
using vehicle_project_editing::RigidBodyAttachmentState;
using vehicle_project_editing::VehicleProjectEditingSession;

ElementReference RigidBody(const std::string& name) {
    return {ElementKind::kRigidBody, name};
}

// The record of `records` named `name`.
template <typename Record>
const Record& Named(const std::vector<Record>& records, std::string_view name) {
    const auto found = std::ranges::find(records, name, &Record::name);
    Require(found != records.end(), "no record is named '" + std::string(name) + "'");
    return *found;
}

bool MovesFreely(const VehicleProject& project, const std::string& body) {
    return Named(project.vehicle_definition.rigid_bodies, body).moves_freely_in_world;
}

// The free body starts at the origin with identity rotation.
bool HasZeroFreeBodyRecords(const VehicleProject& project, const std::string& body) {
    const vehicle_project::FreeBodyInitialState* const pose = FindInitialPose(project, body);
    return pose != nullptr && *pose == vehicle_project::FreeBodyInitialState{.body_name = body};
}

bool HasNoFreeBodyRecords(const VehicleProject& project, const std::string& body) {
    return FindInitialPose(project, body) == nullptr;
}

PropertyValuesByName Ends(const std::string& other_end, const std::string& body_end) {
    return {{"parent_frame_name", ReferencedElementName{other_end}},
            {"child_frame_name", ReferencedElementName{body_end}}};
}

// The properties of a small box, its mass and inertia.
PropertyValuesByName Box() {
    return {{"mass_kilograms", 10.0},
            {"inertia_moments_about_center_of_mass_kilogram_square_meters",
             Eigen::Vector3d::Ones().eval()}};
}

// --- Taking a joint ----------------------------------------------------------

// GZ18's free front bogie frame hung on the car body by a weld: it no longer
// states that it moves freely, its independent initial pose is gone and the weld's child end is on
// it, in one edit that one undo takes back whole, pose included; the project passes its check.
void VerifyFreeBodyTakingAJoint(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    RequireCheckPasses(session, "GZ18 as opened");
    const std::string bogie = "front_bogie_frame";
    const ElementReference weld{ElementKind::kWeldJoint, "front_bogie_frame_weld"};

    const std::optional<ElementReference> hung_on =
        RequireAccepted(session.SetRigidBodyAttachment(
                            bogie, JointAttachment{weld.kind, weld.name, Ends("carbody", bogie)}),
                        "hanging the free front bogie frame on the car body by a weld");
    const VehicleProject& hung = session.project();
    const configuration::VehicleWeldJointDefinition& record =
        Named(hung.vehicle_definition.weld_joints, weld.name);
    Require(hung_on == weld && session.revision() == 1 && session.can_undo(),
            "hanging a free body on a joint did not return the joint as one edit");
    Require(!MovesFreely(hung, bogie) && HasNoFreeBodyRecords(hung, bogie) &&
                record.child_frame_name == bogie && record.parent_frame_name == "carbody",
            "a free body hung on a weld still moves freely, keeps a free body's records, or is "
            "not on the weld's child end");
    Require(ReadRigidBodyAttachment(hung, bogie).joint == weld &&
                ReadRigidBodyAttachment(hung, bogie).held_at == RigidBody("carbody"),
            "a free body hung on a weld does not read as hanging on it, held at the car body");
    RequireCheckPasses(session, "GZ18 with its front bogie frame welded to the car body");

    session.Undo();
    Require(SameProject(opened, session.project()),
            "one undo did not bring back the free front bogie frame with its initial pose");
}

// GZ18's car body, which nothing singles out, reads free with no note like
// any free body and takes a joint: hung on the front bogie frame by a weld, it
// loses its independent initial pose, in one edit that one undo
// takes back.
void VerifyCarBodyTakingAJoint(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const RigidBodyAttachment free = ReadRigidBodyAttachment(opened, "carbody");
    Require(free.state == RigidBodyAttachmentState::kFree && free.can_take_joint &&
                !free.note.has_value(),
            "GZ18's car body does not read free, able to take a joint, with no note");

    const ElementReference weld{ElementKind::kWeldJoint, "carbody_weld"};
    const std::optional<ElementReference> hung_on = RequireAccepted(
        session.SetRigidBodyAttachment(
            "carbody", JointAttachment{weld.kind, weld.name, Ends("front_bogie_frame", "carbody")}),
        "hanging GZ18's car body on the front bogie frame by a weld");
    const RigidBodyAttachment hung = ReadRigidBodyAttachment(session.project(), "carbody");
    Require(hung_on == weld && session.revision() == 1 &&
                !MovesFreely(session.project(), "carbody") &&
                HasNoFreeBodyRecords(session.project(), "carbody") && hung.joint == weld &&
                hung.held_at == RigidBody("front_bogie_frame") && !hung.note.has_value(),
            "GZ18's car body hung on a weld does not hang on it, without a free body's records, "
            "in one edit");
    session.Undo();
    Require(SameProject(opened, session.project()),
            "one undo did not bring back the free car body with its initial pose");
}

// Refused, changing nothing: a joint whose other end is on the body's own
// branch, or whose end on the body is not the body's, naming the joint and
// that end; a kind that is no joint kind, naming the body.
void VerifyTakingAJointRefusals(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject before = session.project();
    const ElementReference weld{ElementKind::kWeldJoint, "refused_weld"};
    const auto take_weld = [&](const std::string& body, const std::string& other_end,
                               const std::string& body_end) {
        return session.SetRigidBodyAttachment(
            body, JointAttachment{weld.kind, weld.name, Ends(other_end, body_end)});
    };
    const auto require_refused = [&](const auto& outcome, const ElementReference& subject,
                                     const std::optional<std::string>& property_name,
                                     const std::string& what) {
        RequireRefused(outcome, subject, property_name, session, before, 0, false, what);
    };

    // The axlebox carrier hangs below the wheelset.
    require_refused(take_weld("front_leading_wheelset", "front_leading_right_axlebox_carrier",
                              "front_leading_wheelset"),
                    weld, "parent_frame_name",
                    "a wheelset held at a frame of an axlebox carrier hanging below it");
    require_refused(take_weld("front_bogie_frame", "front_bogie_frame", "front_bogie_frame"), weld,
                    "parent_frame_name", "a body held at its own frame");
    require_refused(take_weld("front_bogie_frame", "carbody", "rear_bogie_frame"), weld,
                    "child_frame_name", "a joint whose end on the body names another body");
    require_refused(
        session.SetRigidBodyAttachment(
            "front_bogie_frame", JointAttachment{ElementKind::kFixedFrame, "not_a_joint", {}}),
        RigidBody("front_bogie_frame"), std::nullopt,
        "a body attached by a kind that is not a joint kind");
}

// GZ18's front carbody interface body, welded to the car body, takes a
// revolute joint under the weld's name, with the same ends: the weld is gone
// and the body hangs on the revolute joint.
void VerifyHangingBodyTakingAnotherKind(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const std::string body = "front_carbody_interface_body";
    const configuration::VehicleWeldJointDefinition& weld =
        Named(gz18.definition.weld_joints, body + "_weld");
    const ElementReference revolute{ElementKind::kRevoluteJoint, weld.name};

    const std::optional<ElementReference> hung_on = RequireAccepted(
        session.SetRigidBodyAttachment(
            body, JointAttachment{revolute.kind, revolute.name,
                                  Ends(weld.parent_frame_name, weld.child_frame_name)}),
        "a welded body taking a revolute joint under the weld's name");
    const VehicleProject& changed = session.project();
    const configuration::VehicleRevoluteJointDefinition& record =
        Named(changed.vehicle_definition.revolute_joints, revolute.name);
    Require(hung_on == revolute && session.revision() == 1 &&
                !vehicle_project::ContainsElement(changed, {ElementKind::kWeldJoint, weld.name}) &&
                record.parent_frame_name == weld.parent_frame_name &&
                record.child_frame_name == weld.child_frame_name && !MovesFreely(changed, body) &&
                HasNoFreeBodyRecords(changed, body) &&
                ReadRigidBodyAttachment(changed, body).joint == revolute &&
                ReadRigidBodyAttachment(changed, body).held_at ==
                    ElementReference{ElementKind::kFixedFrame, weld.parent_frame_name},
            "a welded body taking a revolute joint under the weld's name does not hang on that "
            "joint alone, held where the weld held it, in one edit");
    session.Undo();
    Require(SameProject(opened, session.project()),
            "one undo did not bring back the weld in place of the revolute joint");
}

// --- Becoming free -----------------------------------------------------------

// A GZ18 axlebox carrier made free: its pivot is gone, and it states that it
// moves freely, at the origin with the identity rotation; the project passes its check.
void VerifyHangingBodyBecomingFree(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const std::string carrier = "front_leading_right_axlebox_carrier";
    const ElementReference pivot{ElementKind::kRevoluteJoint, carrier + "_pivot"};

    const std::optional<ElementReference> hung_on =
        RequireAccepted(session.SetRigidBodyAttachment(carrier, FreeInWorldAttachment{}),
                        "making an axlebox carrier free");
    const VehicleProject& freed = session.project();
    Require(!hung_on.has_value() && session.revision() == 1 &&
                !vehicle_project::ContainsElement(freed, pivot) && MovesFreely(freed, carrier) &&
                HasZeroFreeBodyRecords(freed, carrier) &&
                ReadRigidBodyAttachment(freed, carrier).state == RigidBodyAttachmentState::kFree,
            "an axlebox carrier made free still has its pivot, or lacks a free body's records "
            "at zero offsets and the identity rotation");
    RequireCheckPasses(session, "GZ18 with an axlebox carrier made free");
    session.Undo();
    Require(SameProject(opened, session.project()),
            "one undo did not bring back the axlebox carrier hanging on its pivot");
}

// The contact interface naming `joint` as its independent wheel's pivot.
const configuration::VehicleContactInterfaceDeclaration& InterfaceNaming(
    const ReferenceVehicle& vehicle, const std::string& joint) {
    const auto& interfaces = vehicle.contact_record.declaration.interfaces;
    const auto found = std::ranges::find(
        interfaces, std::optional(joint),
        &configuration::VehicleContactInterfaceDeclaration::independent_wheel_revolute_joint_name);
    Require(found != interfaces.end(), "no contact interface names '" + joint + "'");
    return *found;
}

// An IRW wheel hangs on a pivot its contact interface names: it is refused
// becoming free, and taking a weld, each refusal naming the interface; it
// takes a revolute joint under a new name, and the interface then names that.
void VerifyIrwWheelPivot(const ReferenceVehicle& irw) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(irw), ORVD_TEST_DATA_ROOT);
    const VehicleProject before = session.project();
    const configuration::VehicleRevoluteJointDefinition& pivot =
        irw.definition.revolute_joints.front();
    const std::string wheel = pivot.child_frame_name;
    const std::string interface_name = InterfaceNaming(irw, pivot.name).interface_name;
    const auto require_refused_naming_interface = [&](const auto& outcome,
                                                      const std::string& what) {
        RequireRefused(outcome, RigidBody(wheel), std::nullopt, session, before, 0, false, what);
        Require(
            outcome.error().reason.find("contact interface '" + interface_name + "'") !=
                std::string::npos,
            what + " was refused without naming the contact interface: " + outcome.error().reason);
    };

    require_refused_naming_interface(session.SetRigidBodyAttachment(wheel, FreeInWorldAttachment{}),
                                     "an IRW wheel becoming free");
    require_refused_naming_interface(
        session.SetRigidBodyAttachment(
            wheel, JointAttachment{ElementKind::kWeldJoint, pivot.name + "_weld",
                                   Ends(pivot.parent_frame_name, pivot.child_frame_name)}),
        "an IRW wheel taking a weld");

    const ElementReference replacement{ElementKind::kRevoluteJoint, pivot.name + "_replacement"};
    PropertyValuesByName properties = Ends(pivot.parent_frame_name, pivot.child_frame_name);
    properties.emplace("axis_in_parent_frame", pivot.axis_in_parent_frame);
    const std::optional<ElementReference> hung_on =
        RequireAccepted(session.SetRigidBodyAttachment(
                            wheel, JointAttachment{replacement.kind, replacement.name, properties}),
                        "an IRW wheel taking a revolute joint under a new name");
    const VehicleProject& replaced = session.project();
    const auto& interfaces = replaced.contact_record->definition.declaration.interfaces;
    const auto interface =
        std::ranges::find(interfaces, interface_name,
                          &configuration::VehicleContactInterfaceDeclaration::interface_name);
    Require(
        hung_on == replacement &&
            !vehicle_project::ContainsElement(replaced,
                                              {ElementKind::kRevoluteJoint, pivot.name}) &&
            interface != interfaces.end() &&
            interface->independent_wheel_revolute_joint_name == replacement.name &&
            ReadRigidBodyAttachment(replaced, wheel).joint == replacement &&
            ReadRigidBodyAttachment(replaced, wheel).held_at == RigidBody(pivot.parent_frame_name),
        "an IRW wheel taking a revolute joint under a new name does not hang on it alone, "
        "its contact interface naming it");
}

// --- Unattached and conflicting bodies ---------------------------------------

// A GZ18 axlebox carrier whose pivot was removed is unattached: it becomes
// free, and, that undone, takes its pivot again.
void VerifyUnattachedBody(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const std::string carrier = "front_leading_right_axlebox_carrier";
    const configuration::VehicleRevoluteJointDefinition& pivot =
        Named(gz18.definition.revolute_joints, carrier + "_pivot");
    const ElementReference pivot_element{ElementKind::kRevoluteJoint, pivot.name};
    RequireAccepted(session.RemoveSubject(pivot_element), "removing an axlebox carrier's pivot");
    Require(ReadRigidBodyAttachment(session.project(), carrier).state ==
                RigidBodyAttachmentState::kUnattached,
            "an axlebox carrier without its pivot is not unattached");

    RequireAccepted(session.SetRigidBodyAttachment(carrier, FreeInWorldAttachment{}),
                    "making an unattached body free");
    Require(MovesFreely(session.project(), carrier) &&
                HasZeroFreeBodyRecords(session.project(), carrier),
            "an unattached body made free does not move freely with a free body's records");
    session.Undo();

    PropertyValuesByName properties = Ends(pivot.parent_frame_name, pivot.child_frame_name);
    properties.emplace("axis_in_parent_frame", pivot.axis_in_parent_frame);
    const std::optional<ElementReference> hung_on =
        RequireAccepted(session.SetRigidBodyAttachment(
                            carrier, JointAttachment{pivot_element.kind, pivot.name, properties}),
                        "an unattached body taking its pivot again");
    Require(hung_on == pivot_element && !MovesFreely(session.project(), carrier) &&
                HasNoFreeBodyRecords(session.project(), carrier) &&
                ReadRigidBodyAttachment(session.project(), carrier).joint == pivot_element,
            "an unattached body taking a joint does not hang on it, without a free body's "
            "records");
}

// GZ18 with a weld joining the car body to the free front bogie frame, as a
// project file can hold: the bogie frame, joined to two free bodies, neither
// becomes free nor takes a joint.
void VerifyConflictingBodyChangesNothing(const ReferenceVehicle& gz18) {
    VehicleProject joined = PlacedProjectWithContact(gz18);
    joined.vehicle_definition.weld_joints.push_back({.name = "carbody_to_front_bogie_frame",
                                                     .parent_frame_name = "carbody",
                                                     .child_frame_name = "front_bogie_frame"});
    VehicleProjectEditingSession session(joined, ORVD_TEST_DATA_ROOT);
    const std::string bogie = "front_bogie_frame";
    Require(ReadRigidBodyAttachment(joined, bogie).state == RigidBodyAttachmentState::kConflicting,
            "a free body welded to another free body is not conflicting");
    RequireRefused(session.SetRigidBodyAttachment(bogie, FreeInWorldAttachment{}), RigidBody(bogie),
                   std::nullopt, session, joined, 0, false, "a conflicting body becoming free");
    RequireRefused(session.SetRigidBodyAttachment(
                       bogie, JointAttachment{ElementKind::kRevoluteJoint, "conflicting_hinge",
                                              Ends("rear_bogie_frame", bogie)}),
                   RigidBody(bogie), std::nullopt, session, joined, 0, false,
                   "a conflicting body taking a joint");
}

// --- Creating ----------------------------------------------------------------

void VerifyNestedAttachment(const ReferenceVehicle& gz18) {
    vehicle_project::SubsystemDefinition leaf;
    leaf.vehicle_definition.rigid_bodies.push_back({.name = "base"});
    vehicle_project::SubsystemDefinition group;
    group.subsystems = {{"left", leaf}, {"right", leaf}};
    auto project = PlacedProjectWithContact(gz18);
    project.subsystems.push_back({"group", std::move(group)});
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    const std::string owner = "group/right";
    const auto& instances = session.project().subsystems;
    const auto model = [&]() -> const auto& { return SubsystemInstanceAt(instances, owner).model; };

    const ElementReference marker{ElementKind::kFixedFrame, owner + "/mount"};
    const auto made = session.AddElement(marker.kind, "mount",
                                         {{"body_name", ReferencedElementName{"base"}}}, owner);
    Require(RequireAccepted(made, "add a nested marker") == marker && !model().initial_state,
            "a marker must keep its address and leave an absent initial state absent");

    RequireAccepted(session.SetRigidBodyAttachment(owner + "/base", FreeInWorldAttachment{}),
                    "free the base in its own model");
    Require(model().initial_state->free_bodies.front().body_name == "base" &&
                model().initial_state->reference_frame == vehicle_project::InitialStateReferenceFrame::kWorld,
            "freeing a body in a layer without initial state must store its initial pose");
    session.Undo();
    Require(!model().initial_state, "undo must restore the absent state");
    Require(RequireAccepted(session.AddRigidBody("payload", Box(), FreeInWorldAttachment{}, owner),
                            "create a free body in a nested model") == RigidBody(owner + "/payload") &&
                model().initial_state->free_bodies.front().body_name == "payload",
            "creating a free body in a layer without initial state must store its initial pose");
    const ElementReference weld{ElementKind::kWeldJoint, owner + "/weld"};
    Require(RequireAccepted(session.SetRigidBodyAttachment(owner + "/base",
                JointAttachment{weld.kind, "weld", Ends("payload", "mount")}), "add nested weld") == weld,
            "the new weld must be selected by full address");
    const auto attachment = ReadRigidBodyAttachment(session.project(), owner + "/base");
    Require(attachment.joint == weld && attachment.held_at == RigidBody(owner + "/payload") &&
                std::ranges::contains(attachment.frames_it_can_be_held_at, RigidBody("payload")),
            "the current support must remain a legal local candidate for a replacement joint");
    const auto& record = model().vehicle_definition.weld_joints.front();
    Require(record.parent_frame_name == "payload" && record.child_frame_name == "mount" &&
                SubsystemInstanceAt(instances, "group/left").model.vehicle_definition.fixed_frames.empty(),
            "joint endpoints must be local and edits confined to the addressed model");
    const auto bad = session.SetRigidBodyAttachment(owner + "/base",
        JointAttachment{weld.kind, "weld", Ends("mount", "base")});
    Require(!bad && bad.error().subject == vehicle_project_editing::PropertySubject{weld} &&
                bad.error().property_name == "parent_frame_name",
            "a refused nested attachment must name the joint's complete address and field");
    session.Undo();
    Require(model().vehicle_definition.weld_joints.empty(), "one undo must remove the nested weld");
}

void VerifyJointReactionSelections(const ReferenceVehicle& gz18) {
    vehicle_project::SubsystemDefinition leaf;
    leaf.vehicle_definition.rigid_bodies.push_back({.name = "body"});
    leaf.vehicle_definition.prismatic_joints.push_back({"slide", "world", "body"});
    auto project = PlacedProjectWithContact(gz18);
    project.subsystems = {{"car", leaf}, {"car2", leaf}};
    project.joint_reactions = {"car/slide", "car2/slide"};
    VehicleProjectEditingSession session(std::move(project), ORVD_TEST_DATA_ROOT);
    const auto expect = [&](std::vector<std::string> selections) {
        Require(session.project().joint_reactions == selections, "incorrect joint reaction selection");
    };
    const ElementReference slide{ElementKind::kPrismaticJoint, "car/slide"};
    const vehicle_project_editing::InstanceSubject car{"car"};
    RequireAccepted(session.SetSubjectProperty(slide, "name", vehicle_project_editing::ElementOwnName{"guidance"}),
                    "rename the selected prismatic joint");
    expect({"car/guidance", "car2/slide"});
    RequireAccepted(session.SetSubjectProperty(car, "name", vehicle_project_editing::ElementOwnName{"unit"}),
                    "rename its instance");
    expect({"unit/guidance", "car2/slide"});
    session.Undo();
    session.Undo();
    expect({"car/slide", "car2/slide"});

    RequireAccepted(session.SetRigidBodyAttachment("car/body",
        JointAttachment{ElementKind::kWeldJoint, "lock", Ends("world", "body")}), "replace the selected joint");
    expect({"car/lock", "car2/slide"});
    RequireAccepted(session.SetRigidBodyAttachment("car/body", FreeInWorldAttachment{}), "release the body");
    expect({"car2/slide"});
    Require(!session.Undo(), "undoing an attachment change must retain an empty tree selection");
    expect({"car/lock", "car2/slide"});
    session.Undo();
    Require(RequireAccepted(session.RemoveSubject(slide), "remove the joint") == std::vector{slide},
            "removing an output's joint must not remove another element");
    expect({"car2/slide"});
    session.Undo();
    RequireAccepted(session.RemoveSubject(car), "remove the instance containing the joint");
    expect({"car2/slide"});
    session.Undo();
    expect({"car/slide", "car2/slide"});
}

// A new free rigid body takes the supplied initial position.
void VerifyCreatingAFreeBody(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const std::string body = "created_free_box";
    PropertyValuesByName properties = Box();
    properties.emplace("initial_state.position_meters", Eigen::Vector3d(2.5, 0.25, 1.5));
    Require(RequireAccepted(session.AddRigidBody(body, properties, FreeInWorldAttachment{}),
                            "creating a free body") == RigidBody(body) &&
                session.revision() == 1,
            "creating a free body did not return it as one edit");
    const VehicleProject& created = session.project();
    const vehicle_project::FreeBodyInitialState* const pose = FindInitialPose(created, body);
    Require(MovesFreely(created, body) && pose != nullptr && pose->position_meters.x() == 2.5 &&
                pose->position_meters.y() == 0.25 && pose->position_meters.z() == 1.5 &&
                ReadRigidBodyAttachment(created, body).state == RigidBodyAttachmentState::kFree,
            "a body created free does not have the supplied initial position");
}

// A rigid body created with a ball joint on the car body: one edit
// creating both, the joint's child end the new body, without a free body's
// records; the project passes its check, and one undo takes both away.
void VerifyCreatingABodyWithAJoint(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject opened = session.project();
    const std::string body = "hung_box";
    const ElementReference ball_joint{ElementKind::kBallRpyJoint, "hung_box_joint"};
    const Eigen::Vector3d default_angles(0.12, -0.24, 0.36);
    RequireAccepted(
        session.AddRigidBody(
            body, Box(),
            JointAttachment{ball_joint.kind,
                            ball_joint.name,
                            {{"parent_frame_name", ReferencedElementName{"carbody"}},
                             {"default_roll_pitch_yaw_angles_radians", default_angles}}}),
        "creating a body hanging on a ball joint on the car body");
    const VehicleProject& created = session.project();
    const auto& record = Named(created.vehicle_definition.ball_rpy_joints, ball_joint.name);
    const auto& initial = created.initial_state.ball_rpy_joints;
    const auto coordinates = std::ranges::find(
        initial, ball_joint.name, &configuration::BallRpyJointStartupState::joint_name);
    Require(coordinates != initial.end() &&
                coordinates->roll_pitch_yaw_angles_radians == default_angles,
            "a new ball joint must start at its mechanical default angles");
    Require(session.revision() == 1 && !MovesFreely(created, body) &&
                HasNoFreeBodyRecords(created, body) && record.child_frame_name == body &&
                record.parent_frame_name == "carbody" &&
                ReadRigidBodyAttachment(created, body).joint == ball_joint &&
                ReadRigidBodyAttachment(created, body).held_at == RigidBody("carbody"),
            "a body created with a joint is not one edit creating both, the joint's child end on "
            "the body and its other end on the car body, without a free body's records");
    RequireCheckPasses(session, "GZ18 with a box hanging on the car body");
    session.Undo();
    Require(SameProject(opened, session.project()),
            "one undo did not take away both the created body and its joint");
}

// Refused, changing nothing: a joint name already taken, naming the joint and
// its name, whether a body is created with it or takes it; a new body's joint
// whose end on the body is given; an initial position given to a body created
// with a joint, naming the body and that property; and a rigid body or a
// joint through AddElement.
void VerifyCreationRefusals(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const VehicleProject before = session.project();
    const auto require_refused = [&](const auto& outcome, const ElementReference& subject,
                                     const std::optional<std::string>& property_name,
                                     const std::string& what) {
        RequireRefused(outcome, subject, property_name, session, before, 0, false, what);
    };
    const ElementReference taken{ElementKind::kRevoluteJoint,
                                 gz18.definition.revolute_joints.front().name};
    const PropertyValuesByName on_carbody{{"parent_frame_name", ReferencedElementName{"carbody"}}};

    require_refused(session.AddRigidBody("clashing_box", Box(),
                                         JointAttachment{taken.kind, taken.name, on_carbody}),
                    taken, "name", "a body created with a joint under a joint's name");
    require_refused(session.SetRigidBodyAttachment(
                        "front_bogie_frame", JointAttachment{taken.kind, taken.name,
                                                             Ends("carbody", "front_bogie_frame")}),
                    taken, "name", "a body taking a joint under a joint's name");
    const ElementReference hinge{ElementKind::kRevoluteJoint, "box_hinge"};
    require_refused(
        session.AddRigidBody("box", Box(),
                             JointAttachment{hinge.kind, hinge.name, Ends("carbody", "carbody")}),
        hinge, "child_frame_name", "a new body's joint with its end on the body given");
    PropertyValuesByName placed = Box();
    placed.emplace("initial_state.position_meters", Eigen::Vector3d(1, 0, 0));
    require_refused(session.AddRigidBody("placed_box", placed,
                                         JointAttachment{hinge.kind, hinge.name, on_carbody}),
                    RigidBody("placed_box"), "initial_state.position_meters",
                    "an initial position given to a body created with a joint");
    require_refused(session.AddElement(ElementKind::kRigidBody, "box", Box()), RigidBody("box"),
                    std::nullopt, "a rigid body created through AddElement");
    const ElementReference weld{ElementKind::kWeldJoint, "lone_weld"};
    require_refused(session.AddElement(weld.kind, weld.name, Ends("carbody", "front_bogie_frame")),
                    weld, std::nullopt, "a joint created through AddElement");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 9) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_rigid_body_attachment_changes GZ18_VEHICLE "
                     "GZ18_STARTUP_STATE GZ18_CONTACT IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT "
                     "STRAIGHT_TRACK CROSS_SECTION\n");
        return 2;
    }
    try {
        const ReferenceVehicle gz18 =
            editing_verification::LoadReferenceVehicle(argv[1], argv[2], argv[3], argv[7], argv[8]);
        const ReferenceVehicle irw =
            editing_verification::LoadReferenceVehicle(argv[4], argv[5], argv[6], argv[7], argv[8]);
        VerifyFreeBodyTakingAJoint(gz18);
        VerifyCarBodyTakingAJoint(gz18);
        VerifyTakingAJointRefusals(gz18);
        VerifyHangingBodyTakingAnotherKind(gz18);
        VerifyHangingBodyBecomingFree(gz18);
        VerifyIrwWheelPivot(irw);
        VerifyUnattachedBody(gz18);
        VerifyConflictingBodyChangesNothing(gz18);
        VerifyNestedAttachment(gz18);
        VerifyJointReactionSelections(gz18);
        VerifyCreatingAFreeBody(gz18);
        VerifyCreatingABodyWithAJoint(gz18);
        VerifyCreationRefusals(gz18);
        std::puts("vehicle project rigid body attachment changes passed for GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project rigid body attachment changes: %s\n", error.what());
        return 1;
    }
}
