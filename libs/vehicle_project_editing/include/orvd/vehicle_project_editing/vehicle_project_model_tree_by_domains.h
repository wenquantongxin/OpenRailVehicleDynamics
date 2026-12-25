#pragma once

#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"

// The model tree an interface shows a project as: the project's records
// arranged in domains, as SIMPACK's model tree arranges elements in
// categories, so that the interface draws it without knowing a domain, an
// element kind or a settings word.
//
// The tree is made from the records alone, whatever a check would say of
// them, and every element of the outline is one row of it, exactly once. Its
// first level is the domains, in this order:
// - Globals: gravity, model identity, initial conditions, views, and simulation settings.
// - Bodies: every rigid body, with its markers (fixed frames) and visual parts. An
//   unattached or conflicting body's row carries its attachment's note
//   (vehicle_project_rigid_body_attachments.h). Markers and shapes naming a body the
//   project does not have are listed under "Owner not found", where they can
//   be seen and repaired.
// - Joints and force elements: each one list, in outline order. A kind is a
//   tag of the rows of such a list, not a level of it, and a kind without
//   elements has no row. The joints row creates no joint on its own: it
//   attaches one of the bodies it lists, the free bodies that can take a joint
//   and the unattached ones.
// - Constraints: one list, which creates a constraint between two frames. Like joints and
//   force elements it is there at every level that has mechanics of its own.
// - Wheel-rail: the wheel and the contact computation, which are
//   settings, and the contact carriers, each with the contact interfaces
//   naming it; interfaces naming a carrier the project does not have are
//   listed under "Owner not found". Without a contact record the domain has no
//   rows and a note saying so.
// - Track: line geometry with its profile tables, the track cross section, and
//   track irregularity with its spectrum parameters and channels. Each settings
//   row offers its own commands in the property panel.
//   A project without a line marks the domain unconfigured.
// - Subsystems: instances in declaration order. Each instance lists its own bodies,
//   joints, forces, contact declarations and nested instances. An instance and its
//   elements are addressed from the root. A row creates elements in its own model;
//   fixed reference properties are relative to that model.
// A row's offers say what its "+" creates and with which properties fixed: a
// marker or shape on its body, a contact interface on its carrier. A row with neither
// offers nor bodies to attach has no "+".
//
// Element keys follow names and their children follow the parent. An indexed row's
// key follows its declaration index.

namespace orvd::vehicle_project_editing {

// One element a row creates: its kind, and the properties it is created with
// that the creation cannot change.
struct ModelTreeCreationOffer {
    vehicle_project::ElementKind kind{vehicle_project::ElementKind::kRigidBody};
    PropertyValuesByName fixed_properties{};
};

struct ModelTreeChoiceOption {
    std::string label;
    std::string value;
};

inline constexpr std::string_view kNoIrregularityChoice = "none:";
inline constexpr char kManifestUpload[] = "manifest";
inline constexpr char kSeriesUploads[] = "series";
inline constexpr char kDatasetIdentifier[] = "identifier";

struct IrregularityColumnFields {
    explicit IrregularityColumnFields(std::string channel)
        : file(channel + "_file"), station(channel + "_station"), value(channel + "_value") {}
    std::string file, station, value;
};

struct ModelTreeChoiceAction {
    std::string command;
    std::string parameter;
    Title title;
    std::vector<ModelTreeChoiceOption> options;
};

struct CommandFormField {
    std::string name;
    Title title;
    std::string kind;  // text, number, file, files, or choices
    bool required;
    std::string accept{};
    // Of a choices field, which takes any number of them.
    std::vector<ModelTreeChoiceOption> options{};
};
struct ModelTreeFormAction {
    std::string command;
    Title title;
    std::vector<CommandFormField> fields{};
    // What applying it changes, shown before it is applied.
    std::optional<Title> note{};
    // What it leaves unchanged. The list can be long.
    std::vector<std::string> keeps{};
    // Whether the command can be asked what applying it would change.
    bool previews{false};
};

struct ModelTreeNode {
    // Unique in the tree.
    std::string key;
    // Absent for element and instance rows, which show the local name from their address.
    std::optional<Title> title{};
    // What selecting the row selects; absent for a row that only groups or
    // only says what it is.
    std::optional<PropertySubject> subject{};
    // False for what the product does not provide yet: such a row has no
    // subject, no offers and no children, and its note says what will be
    // there.
    bool provided{true};
    // One line shown with the row.
    std::optional<Title> note{};
    std::vector<ModelTreeCreationOffer> creates{};
    bool adds_subsystem{false};
    // The rigid bodies the row's "+" attaches, in outline order: empty but for
    // the joints row.
    std::vector<vehicle_project::ElementReference> attaches{};
    // Commands offered in the settings panel when this row is selected.
    std::vector<std::variant<ModelTreeChoiceAction, ModelTreeFormAction>> actions{};
    std::vector<ModelTreeNode> children{};
};

// The domains of the project's model tree, in the order above.
[[nodiscard]] std::vector<ModelTreeNode> DescribeModelTree(
    const vehicle_project::VehicleProject& project,
    const std::vector<ModelTreeChoiceOption>& track_geometries = {},
    const std::vector<ModelTreeChoiceOption>& cross_sections = {},
    const std::vector<ModelTreeChoiceOption>& irregularities = {}, bool definition = false,
    const std::vector<ModelTreeChoiceOption>& tyre_properties = {});

// The name people know `kind` by: a row's tag in a list of several kinds, and
// a choice among the kinds a row creates.
[[nodiscard]] Title ElementKindTitle(vehicle_project::ElementKind kind);

}  // namespace orvd::vehicle_project_editing
