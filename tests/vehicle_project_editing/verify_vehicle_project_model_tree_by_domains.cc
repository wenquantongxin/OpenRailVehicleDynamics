#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_model_tree_by_domains.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// The model tree by domains, on both bundled vehicles as the modelling
// service opens them: every element of the outline is one row, exactly once;
// each marker hangs under the body it names and each contact interface under
// the carrier it names; joints and force elements are each one list in
// outline order; the domains come in the contract's order, provided or not;
// keys are unique; each row offers what the contract says it creates, the
// joints row nothing; the joints row attaches every free body; and
// no body's row has a note. The tree follows
// edits, keeping the keys of the rows an edit leaves alone; a body left
// unattached by a removed joint, and the bodies a joint joins to two free
// bodies, carry their attachment's note, and the joints row attaches the
// former; markers and interfaces whose owner the project does not have are
// listed under "Owner not found", and records repeating a kind and a name each
// have a row of their own; a project without a contact record has an empty
// wheel-rail domain with its note; and a project that fails its check has the
// same tree.

namespace {

using namespace orvd;
using editing_verification::Fail;
using editing_verification::PlacedProjectWithContact;
using editing_verification::ReferenceVehicle;
using editing_verification::Require;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;
using vehicle_project_editing::ModelTreeCreationOffer;
using vehicle_project_editing::ModelTreeNode;
using vehicle_project_editing::ProjectSettings;
using vehicle_project_editing::PropertySubject;
using vehicle_project_editing::PropertyValue;
using vehicle_project_editing::ReferencedElementName;
using vehicle_project_editing::Title;
using vehicle_project_editing::VehicleProjectEditingSession;

// The joint and force element kinds, as the contract groups them, stated here
// independently of the library.
constexpr std::array kJointKinds{ElementKind::kRevoluteJoint, ElementKind::kBallRpyJoint,
                                 ElementKind::kPrismaticJoint, ElementKind::kWeldJoint};
constexpr std::array kForceElementKinds{
    ElementKind::kTranslationalSpringDamper,
    ElementKind::kRollSpringDamperCouple,
    ElementKind::kSeriesSpringViscousDamper,
    ElementKind::kPointToPointSeriesSpringBilinearDamper,
    ElementKind::kSaturatedPiecewiseLinearDamper,
    ElementKind::kReferenceFrameLinearBushing,
    ElementKind::kPointToPointLinearSpringDamper,
    ElementKind::kPointToPointHystereticSpring,
    ElementKind::kPointPlaneContact,
    ElementKind::kRevoluteSpringDamper,
    ElementKind::kPrescribedForce,
    ElementKind::kActiveTorqueCouple,
};

std::string Describe(const ElementReference& element) {
    return std::string(vehicle_project::DescribeElement(element));
}

// One row of the tree and the rows above it, the domain first.
struct VisitedRow {
    const ModelTreeNode* row;
    std::vector<const ModelTreeNode*> above;
};

void CollectRows(const std::vector<ModelTreeNode>& nodes, std::vector<const ModelTreeNode*>& above,
                 std::vector<VisitedRow>& rows) {
    for (const ModelTreeNode& node : nodes) {
        rows.push_back({&node, above});
        above.push_back(&node);
        CollectRows(node.children, above, rows);
        above.pop_back();
    }
}

// Every row, depth first.
std::vector<VisitedRow> RowsOf(const std::vector<ModelTreeNode>& tree) {
    std::vector<VisitedRow> rows;
    std::vector<const ModelTreeNode*> above;
    CollectRows(tree, above, rows);
    return rows;
}

const ElementReference* ElementOf(const ModelTreeNode& row) {
    return row.subject.has_value() ? std::get_if<ElementReference>(&*row.subject) : nullptr;
}

// The elements the rows select, in tree order.
std::vector<ElementReference> ElementsOf(const std::vector<ModelTreeNode>& rows) {
    std::vector<ElementReference> elements;
    for (const ModelTreeNode& row : rows) {
        if (const ElementReference* const element = ElementOf(row)) {
            elements.push_back(*element);
        }
    }
    return elements;
}

std::vector<ElementReference> ElementsInTree(const std::vector<ModelTreeNode>& tree) {
    std::vector<ElementReference> elements;
    for (const VisitedRow& visited : RowsOf(tree)) {
        if (const ElementReference* const element = ElementOf(*visited.row)) {
            elements.push_back(*element);
        }
    }
    return elements;
}

// The outline's elements: kind by kind in ElementKind's order, each kind in
// declaration order.
std::vector<ElementReference> OutlineElements(const VehicleProject& project,
                                              std::span<const ElementKind> kinds) {
    std::vector<ElementReference> elements;
    for (const ElementKind kind : kinds) {
        if (kind == ElementKind::kFixedFrame)
            elements.push_back({kind, "world"});
        for (const std::string& name :
             vehicle_project_editing::CollectElementNames(project, kind)) {
            elements.push_back({kind, name});
        }
    }
    return elements;
}

bool SameElements(std::vector<ElementReference> first, std::vector<ElementReference> second) {
    const auto order = [](const ElementReference& left, const ElementReference& right) {
        return std::pair(left.kind, left.name) < std::pair(right.kind, right.name);
    };
    std::ranges::sort(first, order);
    std::ranges::sort(second, order);
    return first == second;
}

const ModelTreeNode& DomainTitled(const std::vector<ModelTreeNode>& tree, std::string_view title) {
    const auto domain = std::ranges::find_if(tree, [title](const ModelTreeNode& node) {
        return node.title.has_value() && node.title->en == title;
    });
    Require(domain != tree.end(), "the tree has no domain titled '" + std::string(title) + "'");
    return *domain;
}

const ModelTreeNode* ChildTitled(const ModelTreeNode& row, std::string_view title) {
    const auto child = std::ranges::find_if(row.children, [title](const ModelTreeNode& node) {
        return node.title.has_value() && node.title->en == title;
    });
    return child == row.children.end() ? nullptr : &*child;
}

// The row selecting `element`, or null.
const ModelTreeNode* RowOf(const std::vector<ModelTreeNode>& tree,
                           const ElementReference& element) {
    for (const VisitedRow& visited : RowsOf(tree)) {
        const ElementReference* const selected = ElementOf(*visited.row);
        if (selected != nullptr && *selected == element) {
            return visited.row;
        }
    }
    return nullptr;
}

// The markers listed under `body`'s row.
std::vector<ElementReference> MarkersOf(const std::vector<ModelTreeNode>& tree,
                                        const ElementReference& body) {
    const ModelTreeNode* const row = RowOf(tree, body);
    Require(row != nullptr, "the tree has no row for " + Describe(body));
    const ModelTreeNode* const markers = ChildTitled(*row, "Markers");
    Require(markers != nullptr, Describe(body) + " has no markers row");
    return ElementsOf(markers->children);
}

std::set<std::string> KeysOf(const std::vector<ModelTreeNode>& tree) {
    std::set<std::string> keys;
    for (const VisitedRow& visited : RowsOf(tree)) {
        keys.insert(visited.row->key);
    }
    return keys;
}

bool OffersExactly(const ModelTreeNode& row, std::span<const ElementKind> kinds) {
    return row.creates.size() == kinds.size() &&
           std::ranges::equal(row.creates, kinds, {}, &ModelTreeCreationOffer::kind) &&
           std::ranges::all_of(row.creates, [](const ModelTreeCreationOffer& offer) {
               return offer.fixed_properties.empty();
           });
}

// The row offers to create one element of `kind` with `property` fixed to
// name `owner`.
bool OffersOneOnOwner(const ModelTreeNode& row, ElementKind kind, const std::string& property,
                      const std::string& owner) {
    return row.creates.size() == 1 && row.creates.front().kind == kind &&
           row.creates.front().fixed_properties.size() == 1 &&
           row.creates.front().fixed_properties.contains(property) &&
           std::get<ReferencedElementName>(row.creates.front().fixed_properties.at(property)) ==
               ReferencedElementName{owner};
}

// The rigid bodies, in outline order, whose rows carry a note.
std::vector<ElementReference> BodiesWithNotes(const std::vector<ModelTreeNode>& tree) {
    std::vector<ElementReference> bodies;
    for (const ModelTreeNode& row : DomainTitled(tree, "Bodies").children) {
        const ElementReference* const body = ElementOf(row);
        if (body != nullptr && row.note.has_value()) {
            bodies.push_back(*body);
        }
    }
    return bodies;
}

// The rigid bodies stating that they move freely, and those named in `also`,
// in outline order.
std::vector<ElementReference> FreeBodiesAnd(const VehicleProject& project,
                                            std::span<const std::string> also) {
    std::vector<ElementReference> bodies;
    for (const configuration::VehicleRigidBodyDefinition& body :
         project.vehicle_definition.rigid_bodies) {
        if (body.moves_freely_in_world || std::ranges::find(also, body.name) != also.end()) {
            bodies.push_back({ElementKind::kRigidBody, body.name});
        }
    }
    return bodies;
}

std::optional<ProjectSettings> SettingsOf(const ModelTreeNode& row) {
    if (!row.subject.has_value() || !std::holds_alternative<ProjectSettings>(*row.subject)) {
        return std::nullopt;
    }
    return std::get<ProjectSettings>(*row.subject);
}

// Two trees with the same rows, keys, titles, subjects, notes, offers and
// bodies to attach.
bool SameTree(const std::vector<ModelTreeNode>& first, const std::vector<ModelTreeNode>& second) {
    return std::ranges::equal(
        first, second, [](const ModelTreeNode& left, const ModelTreeNode& right) {
            const auto same_offer = [](const ModelTreeCreationOffer& a,
                                       const ModelTreeCreationOffer& b) {
                return a.kind == b.kind &&
                       std::ranges::equal(a.fixed_properties, b.fixed_properties,
                                          [](const auto& x, const auto& y) {
                                              return x.first == y.first &&
                                                     std::get<ReferencedElementName>(x.second) ==
                                                         std::get<ReferencedElementName>(y.second);
                                          });
            };
            return left.key == right.key && left.title == right.title &&
                   left.subject == right.subject && left.provided == right.provided &&
                   left.note == right.note &&
                   std::ranges::equal(left.creates, right.creates, same_offer) &&
                   left.attaches == right.attaches && SameTree(left.children, right.children);
        });
}

void VerifyEveryElementOnceInItsPlace(const VehicleProject& project) {
    const std::string& vehicle_name = project.vehicle_definition.vehicle_name;
    const std::vector<ModelTreeNode> tree = vehicle_project_editing::DescribeModelTree(project);

    // The domains, in the contract's order and titles, provided or not.
    const std::vector<Title> domain_titles = {
        {.en = "Globals", .zh = "全局"},       {.en = "Bodies", .zh = "刚体"},
        {.en = "World markers", .zh = "世界标记点"}, {.en = "Angle-driven frames", .zh = "输入转角坐标系"},
        {.en = "Joints", .zh = "铰"},
        {.en = "Force elements", .zh = "力元"}, {.en = "Constraints", .zh = "约束"},
        {.en = "Tyre-road", .zh = "轮胎与路面"}, {.en = "Wheel-rail", .zh = "轮轨"}, {.en = "Track", .zh = "线路"},
        {.en = "Subsystems", .zh = "子系统"}};
    const std::vector<bool> domains_provided(domain_titles.size(), true);
    Require(tree.size() == domain_titles.size(), vehicle_name + ": the tree has an unexpected domain count");
    for (std::size_t index = 0; index < tree.size(); ++index) {
        Require(tree[index].title == domain_titles[index] &&
                    tree[index].provided == domains_provided[index],
                vehicle_name + ": domain " + std::to_string(index) + " is not '" +
                    domain_titles[index].en + "', provided as the contract says");
    }
    // A row not provided yet selects nothing, offers nothing, holds nothing
    // and says what will be there.
    for (const VisitedRow& visited : RowsOf(tree)) {
        const ModelTreeNode& row = *visited.row;
        if (!row.provided) {
            Require(!row.subject.has_value() && row.creates.empty() && row.children.empty() &&
                        row.note.has_value() && !row.note->en.empty() && !row.note->zh.empty(),
                    vehicle_name + ": the row '" + row.title->en +
                        "', not provided yet, is not empty with its note");
        }
    }
    Require(KeysOf(tree).size() == RowsOf(tree).size(), vehicle_name + ": two rows share a key");

    // Every element exactly once.
    Require(SameElements(ElementsInTree(tree),
                         OutlineElements(project, vehicle_project::kElementKinds)),
            vehicle_name + ": the tree does not hold every element of the outline exactly once");

    // The settings rows and the rows not provided yet.
    const ModelTreeNode& globals = DomainTitled(tree, "Globals");
    Require(globals.children.size() == 5 && globals.children[0].key == "views" &&
                !globals.children[0].provided &&
                SettingsOf(globals.children[1]) == ProjectSettings::kGravity &&
                SettingsOf(globals.children[2]) == ProjectSettings::kVehicleIdentity &&
                globals.children[2].title == Title{.en = "Model identity", .zh = "模型标识"} &&
                globals.children[2].note == Title{.en = "Save as gives the model both names.",
                                                  .zh = "另存为时设定这两个名称。"} &&
                SettingsOf(globals.children[3]) == ProjectSettings::kInitialConditions &&
                globals.children[3].provided && globals.children[3].actions.size() == 2 &&
                SettingsOf(globals.children[4]) == ProjectSettings::kSimulationSettings &&
                globals.children[4].provided,
            vehicle_name +
                ": globals must list views, gravity, model identity, initial conditions with their "
                "two solves and simulation settings");
    const auto& track = DomainTitled(tree, "Track").children;
    Require(track.size() == 3 && SettingsOf(track[0]) == ProjectSettings::kTrackGeometry &&
                SettingsOf(track[1]) == ProjectSettings::kTrackCrossSection &&
                SettingsOf(track[2]) == ProjectSettings::kIrregularity,
            vehicle_name + ": track navigation must list the line, cross section and irregularity");
    Require(track[0].children.size() == 3 && ChildTitled(track[0], "Horizontal alignment") &&
                ChildTitled(track[0], "Longitudinal profile") && ChildTitled(track[0], "Superelevation"),
            vehicle_name + ": the three profile tables must be under line geometry");
    Require(track[0].actions.size() == 1 && track[1].actions.size() == 1 &&
                track[1].children.empty() && track[2].actions.size() == 4,
            vehicle_name + ": each track settings page must own its operations");

    // Bodies with their markers; each marker under the body it names.
    const ModelTreeNode& bodies = DomainTitled(tree, "Bodies");
    Require(OffersExactly(bodies, std::array{ElementKind::kRigidBody}),
            vehicle_name + ": the bodies row does not offer exactly a rigid body");
    Require(ElementsOf(bodies.children) ==
                OutlineElements(project, std::array{ElementKind::kRigidBody}),
            vehicle_name + ": the bodies row does not list every rigid body in outline order");
    for (const configuration::VehicleRigidBodyDefinition& body :
         project.vehicle_definition.rigid_bodies) {
        const ElementReference body_element{ElementKind::kRigidBody, body.name};
        const ModelTreeNode& row = *RowOf(tree, body_element);
        const ModelTreeNode* const markers = ChildTitled(row, "Markers");
        Require(markers != nullptr && ChildTitled(row, "Geometry") != nullptr,
                vehicle_name + ": " + Describe(body_element) + " has no markers or geometry row");
        Require(OffersOneOnOwner(*markers, ElementKind::kFixedFrame, "body_name", body.name),
                vehicle_name + ": the markers of " + Describe(body_element) +
                    " do not offer a marker on it");
        std::vector<ElementReference> expected;
        for (const configuration::VehicleFixedFrameDefinition& frame :
             project.vehicle_definition.fixed_frames) {
            if (frame.body_name == body.name) {
                expected.push_back({ElementKind::kFixedFrame, frame.name});
            }
        }
        Require(ElementsOf(markers->children) == expected,
                vehicle_name + ": the markers of " + Describe(body_element) +
                    " are not the fixed frames naming it");
        const auto& geometry = *ChildTitled(row, "Geometry");
        const std::array editable_shapes{ElementKind::kVisualBox, ElementKind::kVisualCylinder,
                                         ElementKind::kVisualSphere};
        Require(std::ranges::equal(geometry.creates, editable_shapes, {},
                                   &ModelTreeCreationOffer::kind) &&
                    std::ranges::all_of(geometry.creates,
                                        [&](const auto& offer) {
                                            return std::get<ReferencedElementName>(
                                                       offer.fixed_properties.at("body_name"))
                                                       .name == body.name;
                                        }),
                vehicle_name + ": geometry creation is not scoped to its rigid body");
    }
    Require(ChildTitled(bodies, "Owner not found") == nullptr,
            vehicle_name + ": every marker's body exists, yet some are under 'Owner not found'");
    Require(BodiesWithNotes(tree).empty(),
            vehicle_name + ": a body that is free or hangs on a joint has a note on its row");

    // Joints and force elements, each one list in outline order. The joints
    // row creates nothing; it attaches every free body.
    const ModelTreeNode& joints = DomainTitled(tree, "Joints");
    Require(joints.creates.empty() &&
                ElementsOf(joints.children) == OutlineElements(project, kJointKinds) &&
                joints.children.size() == OutlineElements(project, kJointKinds).size(),
            vehicle_name + ": the joints are not one list in outline order creating nothing");
    Require(joints.attaches == FreeBodiesAnd(project, {}),
            vehicle_name +
                ": the joints row does not attach exactly the free bodies, in outline order");
    const ModelTreeNode& force_elements = DomainTitled(tree, "Force elements");
    const auto forces = OutlineElements(project, kForceElementKinds);
    Require(
        OffersExactly(force_elements, kForceElementKinds) &&
            ElementsOf(force_elements.children) == forces &&
            force_elements.children.size() == forces.size(),
        vehicle_name +
            ": the force elements are not one list in outline order offering "
            "every force element kind");

    // The wheel-rail settings and the carriers with their interfaces.
    const ModelTreeNode& wheel_rail = DomainTitled(tree, "Wheel-rail");
    Require(wheel_rail.children.size() == 3 &&
                SettingsOf(wheel_rail.children[0]) == ProjectSettings::kWheel &&
                SettingsOf(wheel_rail.children[1]) == ProjectSettings::kContactComputation,
            vehicle_name +
                ": the wheel-rail domain does not begin with the wheel and "
                "the contact computation");
    const ModelTreeNode* const carriers = ChildTitled(wheel_rail, "Contact carriers");
    Require(carriers != nullptr && carriers->note.has_value() &&
                OffersExactly(*carriers, std::array{ElementKind::kContactCarrier}),
            vehicle_name +
                ": the contact carriers row is missing, has no note or does not offer "
                "a carrier");
    const configuration::VehicleContactDeclaration& declaration =
        project.contact_record->definition.declaration;
    Require(ElementsOf(carriers->children) ==
                OutlineElements(project, std::array{ElementKind::kContactCarrier}),
            vehicle_name + ": the carriers row does not list every carrier in outline order");
    for (const ModelTreeNode& carrier_row : carriers->children) {
        const ElementReference& carrier = *ElementOf(carrier_row);
        Require(OffersOneOnOwner(carrier_row, ElementKind::kContactInterface, "carrier_name",
                                 carrier.name),
                vehicle_name + ": " + Describe(carrier) + " does not offer an interface on it");
        std::vector<ElementReference> expected;
        for (const configuration::VehicleContactInterfaceDeclaration& interface :
             declaration.interfaces) {
            if (interface.carrier_name == carrier.name) {
                expected.push_back({ElementKind::kContactInterface, interface.interface_name});
            }
        }
        Require(!expected.empty() && ElementsOf(carrier_row.children) == expected,
                vehicle_name + ": the interfaces under " + Describe(carrier) +
                    " are not those naming it");
    }

    // No element row but a carrier's creates anything, and no row but the
    // joints row attaches anything.
    for (const VisitedRow& visited : RowsOf(tree)) {
        const ElementReference* const element = ElementOf(*visited.row);
        if (element && vehicle_project_editing::IsWorldOrigin(*element)) {
            Require(visited.row->title == Title{"World origin", "世界原点"} && visited.row->creates.empty(),
                    "the built-in origin must have a title and no creation offer");
        } else if (element != nullptr && element->kind != ElementKind::kContactCarrier) {
            Require(visited.row->creates.empty() && !visited.row->title.has_value(),
                    vehicle_name + ": the row of " + Describe(*element) +
                        " has a title or offers to create");
        }
        Require(visited.row == &joints || visited.row->attaches.empty(),
                vehicle_name + ": a row other than the joints row attaches bodies");
    }
}

void VerifyTreeFollowsEdits(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const auto tree = [&session] {
        return vehicle_project_editing::DescribeModelTree(session.project());
    };

    // A frame pointed at another body moves under it, keeping its key, and no
    // key changes.
    const ElementReference carbody{ElementKind::kRigidBody, "carbody"};
    const ElementReference rear_bogie{ElementKind::kRigidBody, "rear_bogie_frame"};
    const std::vector<ElementReference> carbody_markers = MarkersOf(tree(), carbody);
    Require(!carbody_markers.empty(), "GZ18's carbody has no markers");
    const ElementReference moved = carbody_markers.front();
    const std::vector<ModelTreeNode> before_move = tree();
    Require(session.SetSubjectProperty(moved, "body_name", ReferencedElementName{rear_bogie.name})
                .has_value(),
            "pointing a marker at another body was refused");
    const std::vector<ModelTreeNode> after_move = tree();
    const std::vector<ElementReference> rear_markers = MarkersOf(after_move, rear_bogie);
    const std::vector<ElementReference> carbody_markers_after = MarkersOf(after_move, carbody);
    Require(std::ranges::find(rear_markers, moved) != rear_markers.end() &&
                std::ranges::find(carbody_markers_after, moved) == carbody_markers_after.end(),
            "a marker pointed at another body did not move under it");
    Require(KeysOf(before_move) == KeysOf(after_move) &&
                RowOf(before_move, moved)->key == RowOf(after_move, moved)->key,
            "moving a marker changed the keys of the tree's rows");

    // A renamed body keeps its markers under it; the rows it does not hold
    // keep their keys.
    const ElementReference front_bogie{ElementKind::kRigidBody, "front_bogie_frame"};
    const std::vector<ElementReference> front_markers = MarkersOf(after_move, front_bogie);
    Require(!front_markers.empty(), "GZ18's front bogie frame has no markers");
    const auto renamed = session.SetSubjectProperty(
        front_bogie, "name", vehicle_project_editing::ElementOwnName{"front_bogie_frame_renamed"});
    Require(renamed.has_value(), "renaming the front bogie frame was refused");
    const ElementReference renamed_body = std::get<ElementReference>(*renamed);
    const std::vector<ModelTreeNode> after_rename = tree();
    Require(RowOf(after_rename, front_bogie) == nullptr &&
                MarkersOf(after_rename, renamed_body) == front_markers,
            "a renamed body did not keep its markers under it");
    // Only the body's own row and the rows it holds directly, its markers and
    // geometry rows, may change their keys; its markers keep theirs.
    const std::set<std::string> renamed_keys = KeysOf(after_rename);
    const auto is_front_bogie = [&front_bogie](const ModelTreeNode& row) {
        return ElementOf(row) != nullptr && *ElementOf(row) == front_bogie;
    };
    for (const VisitedRow& visited : RowsOf(after_move)) {
        if (!is_front_bogie(*visited.row) &&
            (visited.above.empty() || !is_front_bogie(*visited.above.back()))) {
            Require(renamed_keys.contains(visited.row->key),
                    "renaming a body changed the key of a row it does not hold");
        }
    }

    // A created force element takes its place in the one list.
    const ElementReference spring{ElementKind::kTranslationalSpringDamper, "tree_probe_spring"};
    Require(session
                .AddElement(spring.kind, spring.name,
                            {{"reference_frame_name", ReferencedElementName{"carbody"}},
                             {"opposite_frame_name", ReferencedElementName{rear_bogie.name}}})
                .has_value(),
            "creating a force element was refused");
    const std::vector<ModelTreeNode> after_creation = tree();
    Require(ElementsOf(DomainTitled(after_creation, "Force elements").children) ==
                    OutlineElements(session.project(), kForceElementKinds) &&
                RowOf(after_creation, spring) != nullptr,
            "a created force element is not in the one list of force elements");

    // A removed body takes the rows of its markers with it.
    const auto removed = session.RemoveSubject(rear_bogie);
    Require(removed.has_value(), "removing the rear bogie frame was refused");
    const std::vector<ModelTreeNode> after_removal = tree();
    for (const ElementReference& element : *removed) {
        Require(RowOf(after_removal, element) == nullptr,
                Describe(element) + " was removed but still has a row");
    }
    Require(std::ranges::find(*removed, moved) != removed->end() &&
                SameElements(ElementsInTree(after_removal),
                             OutlineElements(session.project(), vehicle_project::kElementKinds)),
            "removing a body did not take its markers' rows with it");
}

// A body's row carries its attachment's note while the body is unattached or
// conflicting, and only then.
void VerifyBodyRowsCarryAttachmentNotes(const ReferenceVehicle& gz18) {
    // Removing the pivot an axlebox carrier hangs on leaves the carrier
    // unattached: its row says so, and the joints row attaches it.
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const std::string carrier = "front_leading_right_axlebox_carrier";
    Require(session.RemoveSubject(ElementReference{ElementKind::kRevoluteJoint, carrier + "_pivot"}).has_value(),
            "removing the pivot of an axlebox carrier was refused");
    const std::vector<ModelTreeNode> unattached =
        vehicle_project_editing::DescribeModelTree(session.project());
    Require(BodiesWithNotes(unattached) ==
                    std::vector<ElementReference>{{ElementKind::kRigidBody, carrier}} &&
                RowOf(unattached, {ElementKind::kRigidBody, carrier})->note ==
                    Title{.en = "Neither declared free nor connected to the world through joints",
                          .zh = "既没有声明自由，也没有经由铰接入世界"},
            "the row of a body left without its joint does not alone carry the note of an "
            "unattached body");
    const std::array also_attached{carrier};
    Require(DomainTitled(unattached, "Joints").attaches ==
                FreeBodiesAnd(session.project(), also_attached),
            "the joints row does not attach a body left without its joint");

    // A weld joining the car body to a free bogie frame joins the bogie
    // frame, the car body and the bodies welded to it to two free bodies:
    // their rows say so, and the joints row attaches neither free body.
    VehicleProject joined = PlacedProjectWithContact(gz18);
    joined.vehicle_definition.weld_joints.push_back({.name = "carbody_to_front_bogie_frame",
                                                     .parent_frame_name = "carbody",
                                                     .child_frame_name = "front_bogie_frame"});
    const std::vector<ModelTreeNode> conflicting =
        vehicle_project_editing::DescribeModelTree(joined);
    const std::vector<ElementReference> joined_bodies = {
        {ElementKind::kRigidBody, "carbody"},
        {ElementKind::kRigidBody, "front_bogie_frame"},
        {ElementKind::kRigidBody, "front_carbody_interface_body"},
        {ElementKind::kRigidBody, "rear_carbody_interface_body"}};
    Require(BodiesWithNotes(conflicting) == joined_bodies,
            "the rows carrying a note are not those of the bodies joined to two free bodies");
    for (const ElementReference& body : joined_bodies) {
        Require(RowOf(conflicting, body)->note ==
                    Title{.en = "This group of bodies has more than one connection to the world. Keep only one.",
                          .zh = "这组刚体有多条通往世界的连接，请只保留一条"},
                "the row of " + Describe(body) +
                    ", joined to two free bodies, does not carry that note");
    }
    std::vector<ElementReference> attachable = FreeBodiesAnd(joined, {});
    std::erase(attachable, joined_bodies[0]);
    std::erase(attachable, joined_bodies[1]);
    Require(DomainTitled(conflicting, "Joints").attaches == attachable,
            "the joints row attaches a body joined to two free bodies, or leaves out another "
            "free body");
}

void VerifyRecordsAProjectFileCanHold(const ReferenceVehicle& gz18) {
    const VehicleProject opened = PlacedProjectWithContact(gz18);

    // A marker naming no body of the project and an interface naming no
    // carrier of it are listed under "Owner not found" in their domains.
    VehicleProject orphaned = opened;
    configuration::VehicleFixedFrameDefinition orphan_marker;
    orphan_marker.name = "marker_without_body";
    orphan_marker.body_name = "body_not_in_project";
    orphaned.vehicle_definition.fixed_frames.push_back(orphan_marker);
    configuration::VehicleContactInterfaceDeclaration orphan_contact;
    orphan_contact.interface_name = "contact_without_carrier";
    orphan_contact.carrier_name = "carrier_not_in_project";
    orphan_contact.wheel_body_name = "carbody";
    orphaned.contact_record->definition.declaration.interfaces.push_back(orphan_contact);
    const std::vector<ModelTreeNode> tree = vehicle_project_editing::DescribeModelTree(orphaned);
    const ModelTreeNode* const markers_not_found =
        ChildTitled(DomainTitled(tree, "Bodies"), "Owner not found");
    const ModelTreeNode* const contacts_not_found = ChildTitled(
        *ChildTitled(DomainTitled(tree, "Wheel-rail"), "Contact carriers"), "Owner not found");
    Require(markers_not_found != nullptr &&
                ElementsOf(markers_not_found->children) ==
                    std::vector<ElementReference>{{ElementKind::kFixedFrame, orphan_marker.name}},
            "a marker naming no body of the project is not under 'Owner not found'");
    Require(contacts_not_found != nullptr &&
                ElementsOf(contacts_not_found->children) ==
                    std::vector<ElementReference>{
                        {ElementKind::kContactInterface, orphan_contact.interface_name}},
            "an interface naming no carrier of the project is not under 'Owner not found'");
    Require(SameElements(ElementsInTree(tree),
                         OutlineElements(orphaned, vehicle_project::kElementKinds)),
            "a project with records whose owner is missing does not have every element once");

    // Two records of one kind under one name each have a row, under keys of
    // their own.
    VehicleProject repeated = opened;
    repeated.vehicle_definition.rigid_bodies.push_back(
        repeated.vehicle_definition.rigid_bodies.front());
    const std::vector<ModelTreeNode> repeated_tree =
        vehicle_project_editing::DescribeModelTree(repeated);
    Require(KeysOf(repeated_tree).size() == RowsOf(repeated_tree).size() &&
                SameElements(ElementsInTree(repeated_tree),
                             OutlineElements(repeated, vehicle_project::kElementKinds)),
            "a project with a body's record repeated has rows sharing a key or missing");

    // Without a contact record the wheel-rail domain has no rows, and a note.
    VehicleProject without_contact = opened;
    without_contact.contact_record.reset();
    without_contact.vehicle_definition.tyre_road_contacts.push_back(
        {.name = "tyre", .wheel_body_name = opened.vehicle_definition.rigid_bodies.front().name,
         .parameters = {}, .longitudinal_friction = 1.0, .lateral_friction = 1.0});
    const std::vector<ModelTreeNode> tree_without_contact =
        vehicle_project_editing::DescribeModelTree(without_contact);
    constexpr std::array<std::string_view, 3> contact_rows{"constraints", "tyre_road", "wheel_rail"};
    Require(!std::ranges::search(tree_without_contact, contact_rows, {}, &ModelTreeNode::key).empty(),
            "the project's tyre-road domain must sit between constraints and wheel-rail");
    const ModelTreeNode& wheel_rail = DomainTitled(tree_without_contact, "Wheel-rail");
    Require(wheel_rail.children.empty() && wheel_rail.creates.empty() &&
                wheel_rail.note.has_value() &&
                wheel_rail.note->en == "Not configured" && wheel_rail.note->zh == "未配置",
            "the wheel-rail domain of a project without a contact record has rows or no note");
    const auto offers_alone = [](const std::vector<ModelTreeNode>& tree, std::string_view command) {
        const auto& actions =
            DomainTitled(DomainTitled(tree, "Globals").children, "Initial conditions").actions;
        return actions.size() == 1 &&
               std::get<vehicle_project_editing::ModelTreeFormAction>(actions.front()).command ==
                   command;
    };
    Require(offers_alone(tree_without_contact, "solve_running_start"),
            "a vehicle on tyres does not offer the running start alone");
    without_contact.vehicle_definition.tyre_road_contacts.clear();
    Require(offers_alone(vehicle_project_editing::DescribeModelTree(without_contact),
                         "solve_preload"),
            "a project without wheels does not offer the preload alone");

    // A project failing its check has the same tree.
    VehicleProject failing = opened;
    failing.vehicle_definition.rigid_bodies.front().mass_kilograms = 0.0;
    VehicleProjectEditingSession failing_session(failing, ORVD_TEST_DATA_ROOT);
    Require(!failing_session.CheckMechanics().refusals.empty(),
            "a body of zero mass did not fail the check");
    Require(SameTree(vehicle_project_editing::DescribeModelTree(opened),
                     vehicle_project_editing::DescribeModelTree(failing)),
            "the tree of a project failing its check differs");
}

void VerifyNestedInstanceTree(const ReferenceVehicle& vehicle) {
    using vehicle_project::SubsystemDefinition;
    using vehicle_project_editing::InstanceSubject;
    auto leaf = ProjectModel(PlacedProjectWithContact(vehicle));
    leaf.vehicle_definition.fixed_frames.push_back(
        {.name = "marker.with.dots", .body_name = "front_bogie_frame"});
    auto& bogie = *std::ranges::find(leaf.initial_state->free_bodies, "front_bogie_frame",
                                    &vehicle_project::FreeBodyInitialState::body_name);
    bogie.position_meters.x() = 307.85;
    leaf.initial_state->translational_spring_dampers.front().components_kept_by_preload.back() =
        true;
    SubsystemDefinition assembly;
    assembly.subsystems.push_back({"inner", leaf});
    VehicleProject root{.vehicle_definition = {}, .simulation = testing::kSimulationSettingsExample};
    root.subsystems = {{"first", assembly}, {"second", assembly}};
    root.initial_state.point_to_point_hysteretic_springs = {{"free", -1.0, false},
                                                            {"coupler", 0.0, true}};

    const auto tree = vehicle_project_editing::DescribeModelTree(root);
    const auto& instances = DomainTitled(tree, "Subsystems").children;
    Require(instances.size() == 2 &&
                instances[0].subject == PropertySubject{InstanceSubject{"first"}} &&
                instances[1].subject == PropertySubject{InstanceSubject{"second"}},
            "the root's instances are not in declaration order");
    const auto& nested = DomainTitled(instances.front().children, "Subsystems").children;
    Require(nested.size() == 1 && nested.front().subject == PropertySubject{InstanceSubject{"first/inner"}},
            "the nested instance is missing or has the wrong address");
    const auto& contents = nested.front().children;
    const auto name = leaf.wheel_rail_contact_declaration->carriers.front().carrier_name;
    Require(RowOf(contents, {ElementKind::kRigidBody, "first/inner/" + name}) &&
                RowOf(contents, {ElementKind::kContactCarrier, "first/inner/" + name}) &&
                RowOf(contents, {ElementKind::kFixedFrame, "first/inner/marker.with.dots"}),
            "scoped rows lose a kind or split a local name at a dot");
    Require(KeysOf(tree).size() == RowsOf(tree).size(), "two instance rows share a key");
    const auto& solves =
        DomainTitled(DomainTitled(tree, "Globals").children, "Initial conditions").actions;
    Require(solves.size() == 2,
            "a project whose instances have the wheels does not offer the solves for them");
    const auto keeps = [&](std::size_t i) {
        return std::get<vehicle_project_editing::ModelTreeFormAction>(solves[i]).keeps;
    };
    Require(keeps(0) == std::vector<std::string>{"coupler", "first/inner/front_left_air_spring (Z)",
                                                 "second/inner/front_left_air_spring (Z)"} &&
                keeps(1).empty(),
            "the preload does not name what each instance keeps by its full address");
    for (const auto& entry : RowsOf(instances))
        Require(!SettingsOf(*entry.row), "a child row repeats root settings");
    const ElementReference body{ElementKind::kRigidBody, "first/inner/front_bogie_frame"};
    const auto& body_row = *RowOf(contents, body);
    Require(OffersExactly(DomainTitled(contents, "Bodies"), std::array{ElementKind::kRigidBody}) &&
                OffersExactly(DomainTitled(contents, "Angle-driven frames"), std::array{ElementKind::kAngleDrivenFrame}) &&
                OffersExactly(DomainTitled(contents, "Tyre-road"), std::array{ElementKind::kTyreRoadContact}) &&
                OffersOneOnOwner(*ChildTitled(body_row, "Markers"), ElementKind::kFixedFrame,
                                 "body_name", "front_bogie_frame") &&
                std::ranges::contains(DomainTitled(contents, "Joints").attaches, body) &&
                OffersExactly(DomainTitled(contents, "Force elements"), kForceElementKinds),
            "nested model actions must offer its body, local marker, attachment and forces");

    const auto attachment = vehicle_project_editing::ReadRigidBodyAttachment(
        root, "second/inner/front_leading_right_axlebox_carrier");
    Require(attachment.joint == ElementReference{ElementKind::kRevoluteJoint,
                "second/inner/front_leading_right_axlebox_carrier_pivot"} &&
            attachment.held_at == ElementReference{ElementKind::kFixedFrame,
                "second/inner/front_leading_right_axlebox_carrier_pivot_wheelset_side_attachment"} &&
            attachment.can_become_free && attachment.can_take_joint,
            "attachment must identify its instance's endpoints and allow changing the joint");

    const auto properties = vehicle_project_editing::ReadSubjectProperties(root, body);
    const auto position = std::ranges::find_if(properties, [](const auto& reading) {
        return reading.description.name == "initial_state.position_meters";
    });
    Require(position != properties.end() && std::get<Eigen::Vector3d>(*position->value).x() == 307.85 &&
                position->description.component_titles[0].en == "Station",
            "the instance panel must show its effective track station");
    Require(position->description.editable && vehicle_project_editing::CanRemoveSubject(body) &&
                vehicle_project_editing::CanRemoveSubject(InstanceSubject{"first/inner"}),
            "a nested body and its instance must offer removal");
    const auto& leaf_instances = DomainTitled(contents, "Subsystems");
    Require(DomainTitled(tree, "Subsystems").adds_subsystem &&
                DomainTitled(instances.front().children, "Subsystems").adds_subsystem &&
                leaf_instances.adds_subsystem && leaf_instances.children.empty(),
            "every model must allow appending an instance, even a leaf");
}

void VerifyInstanceEdits(const ReferenceVehicle& vehicle) {
    using namespace vehicle_project_editing;
    const ElementReference body{ElementKind::kRigidBody, "car_1/bogie/front_bogie_frame"};
    constexpr std::string_view position = "initial_state.position_meters";
    vehicle_project::SubsystemDefinition parent;
    auto bogie = ProjectModel(PlacedProjectWithContact(vehicle));
    bogie.visual_definition = vehicle_project::VisualDefinition{};
    bogie.visual_definition->boxes.push_back({.name = "box", .body_name = "front_bogie_frame"});
    parent.subsystems.push_back({"bogie", std::move(bogie)});
    VehicleProject root{.vehicle_definition = {},
                        .simulation = testing::kSimulationSettingsExample};
    root.subsystems = {{"car_1", parent}, {"car_10", parent}};
    root.vehicle_definition.force_elements.point_to_point_hysteretic_springs.push_back(
        {.name = "connection",
         .reference_frame_name = "car_1/bogie/front_bogie_frame",
         .opposite_frame_name = "car_10/bogie/front_bogie_frame"});
    VehicleProjectEditingSession session(std::move(root), {});
    const auto read = [&](std::string_view field) {
        const auto values = ReadSubjectProperties(session.project(), body);
        return *std::ranges::find_if(
            values, [&](const auto& value) { return value.description.name == field; });
    };
    const auto initial_position = std::get<Eigen::Vector3d>(*read(position).value);
    auto moved = initial_position;
    moved.x() = -15.0;
    Require(session.SetSubjectProperty(body, position, moved).has_value() &&
                std::get<Eigen::Vector3d>(*read(position).value) == moved,
            "set the position in the nested model");
    session.Undo();
    Require(std::get<Eigen::Vector3d>(*read(position).value) == initial_position,
            "undo must restore the owned initial position");
    session.Redo();
    Require(std::get<Eigen::Vector3d>(*read(position).value) == moved,
            "redo must restore the edited position");
    Require(session.SetSubjectProperty(body, "mass_kilograms", 9000.0).has_value() &&
                std::get<double>(*read("mass_kilograms").value) == 9000.0,
            "set the nested body's mass");

    const ElementReference box{ElementKind::kVisualBox, "car_1/bogie/box"};
    Require(session.SetSubjectProperty(box, "body_name", ReferencedElementName{"rear_bogie_frame"}).has_value(),
            "move an instance's shape to another local body");
    const auto& boxes = SubsystemInstanceAt(session.project().subsystems, "car_1/bogie").model
                            .visual_definition->boxes;
    Require(boxes.size() == 2 && boxes[0].body_name == "rear_bogie_frame" &&
                boxes[1].body_name == "front_bogie_frame",
            "a nested body that gives up its last solid must receive its default cube");

    const ElementReference connection{ElementKind::kPointToPointHystereticSpring, "connection"};
    const auto renamed =
        session.SetSubjectProperty(InstanceSubject{"car_1"}, "name", ElementOwnName{"car.one"});
    const auto& force =
        session.project()
            .vehicle_definition.force_elements.point_to_point_hysteretic_springs.front();
    Require(
        renamed == PropertySubject{InstanceSubject{"car.one"}} &&
            force.reference_frame_name == "car.one/bogie/front_bogie_frame" &&
            force.opposite_frame_name == "car_10/bogie/front_bogie_frame",
        "renaming an instance updates exactly one address segment, preserving relative targets");
    const PropertySubject renamed_body = ElementReference{body.kind, "car.one/bogie/front_bogie_frame"};
    Require(session.Undo(renamed_body) == PropertySubject{body} &&
                session.Redo(InstanceSubject{"car_1"}) == PropertySubject{InstanceSubject{"car.one"}},
            "undo and redo must locate both the renamed instance and its descendants");
    const InstanceSubject first{"car.one"};
    const std::vector<ElementReference> removed{connection};
    Require(session.CollectRemovalConsequences(first)->removed_elements == removed &&
                session.RemoveSubject(first) == removed &&
                session.project().subsystems.size() == 1 &&
                session.project()
                    .vehicle_definition.force_elements.point_to_point_hysteretic_springs.empty(),
            "removing an instance must remove its local connection");
    session.Undo();
    Require(
        session.project().subsystems.size() == 2 &&
            session.project()
                    .vehicle_definition.force_elements.point_to_point_hysteretic_springs.size() ==
                1,
        "one undo must restore the instance and its connection");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 9) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_model_tree_by_domains GZ18_VEHICLE "
                     "GZ18_STARTUP_STATE GZ18_CONTACT IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT "
                     "STRAIGHT_TRACK CROSS_SECTION\n");
        return 2;
    }
    try {
        const ReferenceVehicle gz18 =
            editing_verification::LoadReferenceVehicle(argv[1], argv[2], argv[3], argv[7], argv[8]);
        const ReferenceVehicle irw =
            editing_verification::LoadReferenceVehicle(argv[4], argv[5], argv[6], argv[7], argv[8]);
        VerifyEveryElementOnceInItsPlace(PlacedProjectWithContact(gz18));
        VerifyEveryElementOnceInItsPlace(PlacedProjectWithContact(irw));
        VerifyNestedInstanceTree(gz18);
        VerifyInstanceEdits(gz18);
        VerifyTreeFollowsEdits(gz18);
        VerifyBodyRowsCarryAttachmentNotes(gz18);
        VerifyRecordsAProjectFileCanHold(gz18);
        std::puts("vehicle project model tree by domains passed for GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project model tree by domains: %s\n", error.what());
        return 1;
    }
}
