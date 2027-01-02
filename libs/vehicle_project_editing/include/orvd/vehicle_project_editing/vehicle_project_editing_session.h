#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"
#include "orvd/vehicle_project_editing/vehicle_project_mechanical_check_report.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_rigid_body_attachments.h"
#include "orvd/vehicle_project_editing/vehicle_project_sequences.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"

// The command layer a graphical modelling tool drives over one vehicle
// project: the project being edited, the project file it is associated with if
// any, its undo and redo history, a revision number, whether it has unsaved
// changes, and the preview of the last mechanically drawable revision.
//
// An interface sends commands and shows what comes back; nothing here draws,
// and nothing here knows a window. Whatever an interface can do through a
// session, a test can do without one, saving included.
//
// An edit sets a subject property, changes an indexed table or a body attachment,
// replaces the line geometry, creates an element or removes one, or takes over the
// preload or the running start that a solver finds. Each is made on a copy of the
// project, which becomes the project only when the whole edit is accepted: one undo
// step and one new revision. A refused edit changes neither the project, the history
// nor the revision. A body that loses its last solid shape receives a default cube in
// the same edit.
//
// An edit introduces no reference to an element the project does not contain,
// but it does not judge the references the project already holds: a project
// that opens with problems is repaired one edit at a time, and checking keeps
// reporting what is still wrong. Physical plausibility, a negative stiffness
// or a non-positive mass for instance, and the consistency of joint connections
// are judged by checking as well.
//
// Saving writes the project, whatever state it is in, to a project file
// (vehicle_project_file_reading_and_writing.h). A session opened from a
// vehicle's own files has no file until it is saved as a named project; one
// opened from a project file is associated with that file. Saving as a named
// project gives the project that name as its vehicle name and mechanical
// definition identifier. Those two names are the project's identity rather
// than an edit: every project of the undo and redo history carries the
// current one, so no undo or redo brings an earlier identity back. The session
// knows whether its project differs from the state last saved or, before any
// save, from the state it was opened with, through undo and redo: undoing back
// to that state leaves no unsaved changes, and an edit made after undoing past
// it makes it unreachable, so the changes stay unsaved until the next save.

namespace orvd::vehicle_project {
class AssembledVehicleProject;
}

namespace orvd::vehicle_project_editing {

struct AddedSubsystem {
    InstanceSubject subject;
    bool adopted_contact_settings;
};

// The bodies that accelerate most, by the length of the vector, when the vehicle is released
// from rest in its pose.
struct LargestRemainingAccelerations {
    struct OfBody {
        std::string body_name;
        double magnitude{};
    };
    OfBody of_mass_center_meters_per_second_squared;
    OfBody angular_radians_per_second_squared;
};

struct RemovalConsequences {
    std::vector<vehicle_project::ElementReference> removed_elements;
    std::optional<Title> note{};
};

class VehicleProjectEditingSession {
  public:
    // A session over a project opened from a vehicle's own files, which has no
    // project file yet. Starts at revision 0, with an empty history, no
    // preview and no unsaved changes.
    explicit VehicleProjectEditingSession(vehicle_project::VehicleProject project,
                                          std::filesystem::path data_root);

    // A session over a project read from the project file at `associated_file`,
    // with which it stays associated. Starts as the other constructor does.
    VehicleProjectEditingSession(vehicle_project::VehicleProject project,
                                 vehicle_project::VehicleProjectFileLocation associated_file,
                                 std::filesystem::path data_root);

    VehicleProjectEditingSession(vehicle_project::ProjectDocument document,
                                 std::filesystem::path source_file,
                                 std::filesystem::path data_root);

    static VehicleProjectEditingSession NewFromExample(const std::filesystem::path& file,
        const std::filesystem::path& examples_root, const std::filesystem::path& data_root,
        const std::filesystem::path& run_template, configuration::SimulationSettings simulation);

    [[nodiscard]] std::filesystem::path DocumentPath() const;
    [[nodiscard]] const auto& source_file() const { return source_file_; }
    [[nodiscard]] bool model_only() const { return model_only_; }

    [[nodiscard]] const vehicle_project::VehicleProject& project() const { return project_; }

    // The project file the session was opened from or last saved as; absent
    // for a project opened from a vehicle's own files and not saved yet.
    [[nodiscard]] const std::optional<vehicle_project::VehicleProjectFileLocation>&
    associated_file() const {
        return associated_file_;
    }

    // Whether the project differs from the state last saved or, before any
    // save, from the state the session was opened with.
    [[nodiscard]] bool has_unsaved_changes() const {
        return saved_state_position_ != undo_snapshots_.size();
    }

    // Increases by one with every accepted edit, undo, redo or save that changes the
    // project's names or its imported manifest reference.
    [[nodiscard]] std::uint64_t revision() const { return revision_; }

    [[nodiscard]] bool can_undo() const { return !undo_snapshots_.empty(); }
    [[nodiscard]] bool can_redo() const { return !redo_snapshots_.empty(); }

    // Sets one property of an element, settings page or indexed row
    // (vehicle_project_subject_properties.h), and returns the subject as it is
    // named afterwards: an element renamed under its new name.
    //
    // The edit is checked in this order: the project contains the element, or
    // holds the record required by the settings; the
    // subject has the property, the property is editable, the value holds the
    // property's value kind, and then by what the property holds:
    // - a number, a 3-vector or a curve has only finite numbers;
    // - a rotation is given by its three angles alone, all finite, and the
    //   record then holds the rotation they give: a matrix, or a unit
    //   quaternion for a free body's initial orientation;
    // - a reference names an element of a kind it may name, or names none
    //   where it may;
    // - a token is a listed choice or, for a visual colour, any #RRGGBB;
    // - a new name is not empty, is not `world` for a rigid body or a fixed
    //   frame, and is held by no other element of the element's name space,
    //   shared respectively by bodies and frames, joints, force elements, or visual parts.
    // Renaming changes every reference to the element and every record that
    // follows it: its group memberships, initial records and, for a rigid
    // body, the wheel-pair station list and the owner of its visual parts.
    // SetRigidBodyAttachment changes whether a body moves freely. Representable settings
    // are editable as drafts and their numerical validity is assessed by CheckMechanics.
    [[nodiscard]] std::expected<PropertySubject, SubjectEditRefusal> SetSubjectProperty(
        const PropertySubject& subject, std::string_view property_name, const PropertyValue& value);

    [[nodiscard]] std::expected<AddedSubsystem, SubjectEditRefusal> AddSubsystem(
        const std::string& name, vehicle_project::ProjectFileReference definition,
        const std::string& owner = {}, const std::filesystem::path& examples_root = {});

    // Inserts, removes or moves one row and preserves seams on surviving ordered boundaries.
    [[nodiscard]] std::expected<SequenceSubject, SubjectEditRefusal> EditSequence(
        const SequenceSubject& table, std::size_t index, const SequenceEdit& edit);

    // Samples the current line over a station interval. Invalid line geometry has no plot.
    [[nodiscard]] std::optional<ProfilePlot> ReadPlot(const PropertySubject& subject,
                                                      std::optional<std::array<double, 2>> range,
                                                      std::size_t samples);

    [[nodiscard]] std::expected<vehicle_project::ElementReference, SubjectEditRefusal>
    ReplaceTyreParameters(const std::string& address,
                          const tyre_road_contact::Fe253Parameters& parameters);

    // Finds the nominal spring forces and the wheel loads that hold the vehicle in its stated
    // pose or, where none do, leave it the least acceleration in the mass metric on release
    // from rest, and overwrites the stated ones in one edit. With constraints they are found
    // for the pose closed within rounding, and the stated pose stays. What is set to be kept or
    // has no stiffness stays too. Returns the largest accelerations left over.
    //
    // Throws std::runtime_error when the forces found leave a wheel without compressive
    // support, and what assembling the project throws. Nothing has changed then.
    LargestRemainingAccelerations SolvePreload();

    // Finds the state in which the vehicle starts to run at a speed and overwrites the stated
    // one in one edit: on rails its velocities and series forces, the pose and the target wheel
    // loads staying; on a road its pose, velocities, series forces and lateral tyre forces.
    // Nominal forces stay. See equilibrium::SolveRunningStart.
    //
    // Throws std::runtime_error when no such state is found or a target wheel load cannot be
    // carried, and what assembling the project throws. Nothing has changed then.
    void SolveRunningStart(double speed_meters_per_second);

    // Closes the initial positions and velocities in one edit. Held coordinates stay
    // as stated within rounding. The others follow (configuration::CloseStartOnConstraints).
    // Returns the changes worth reporting for this choice of held coordinates. An empty
    // result leaves the project unchanged.
    //
    // Throws std::invalid_argument when no such start is found, and what assembling the project
    // throws. Nothing has changed then.
    std::vector<configuration::StartChange> CloseStartOnConstraints(
        const configuration::HeldAtStart& held);
    // What CloseStartOnConstraints would change. The project stays as it is.
    [[nodiscard]] std::vector<configuration::StartChange> PreviewClosingStartOnConstraints(
        const configuration::HeldAtStart& held) const;

    // Replaces one part of the track in one edit.
    void ReplaceTrackGeometry(configuration::TrackGeometryRecord geometry);
    void ReplaceTrackCrossSection(configuration::TrackCrossSection section);

    // Creates in the model at `owner` (the root when empty). Names and
    // references are relative to that model. Returned objects have full addresses.
    // The element is its record type's default-constructed value with that name
    // and the given properties, which are set as
    // SetSubjectProperty sets them, in the order DescribeElementProperties
    // lists them.
    //
    // Refused for a rigid body, which AddRigidBody creates with its
    // attachment, and for a joint kind, a joint being created only as a rigid
    // body's attachment. Refused, naming the property at fault where one is,
    // when the kind belongs to a contact record the project does not have,
    // when the name is refused as a rename's would be, when a property given
    // is not one of the kind's or is the element's own name, when a reference
    // that cannot name none is not given, or when one given value is refused.
    // A property that is not editable cannot be given either.
    [[nodiscard]] std::expected<vehicle_project::ElementReference, SubjectEditRefusal> AddElement(
        vehicle_project::ElementKind kind, const std::string& name,
        const PropertyValuesByName& properties, const std::string& owner = {});

    // Appends a new rigid body named `name` with the given properties,
    // attached as `attachment` states: free in the world, or by a new joint
    // whose end on the body, its child_frame_name, names the new body and is
    // therefore not given. One edit, the joint included. The properties only a
    // free body has, its initial pose and velocities, are set once it
    // is attached, so that a body attached by a joint has none to set.
    // Its initial shape is a 1 m cube; omitted mass properties are those of a
    // uniform 1 kg cube centered at the body origin.
    //
    // Refused as AddElement refuses an element's name and properties, as
    // SetRigidBodyAttachment refuses taking the joint, and when the joint's
    // properties give its end on the body.
    [[nodiscard]] std::expected<vehicle_project::ElementReference, SubjectEditRefusal> AddRigidBody(
        const std::string& name, const PropertyValuesByName& properties,
        const RigidBodyAttachmentChoice& attachment, const std::string& owner = {});

    // Changes how the rigid body named `body_name` is attached
    // (vehicle_project_rigid_body_attachments.h) and returns the joint it hangs
    // on afterwards, none when it moves freely. One edit.
    //
    // Becoming free: the body receives an initial pose at the origin with identity
    // rotation; its joint is removed. Refused for a body
    // already free and for a conflicting one, and, naming them, while other
    // elements name the joint it hangs on: such a joint goes, with what names
    // it, only by RemoveSubject.
    //
    // Taking a joint: a joint of the attachment's kind is created with its
    // name and properties, checked as AddElement checks an element's; its
    // child_frame_name names the body or one of its fixed frames, and its
    // parent_frame_name a frame on a body the body does not reach through
    // joints once the joint it hangs on is taken away. A free body stops
    // moving freely and loses its free-body pose; a body
    // hanging on a joint has that joint removed first, so that the new one may
    // take its name, and what named it names the new one. Refused for a
    // conflicting body and for a kind that is no joint kind; naming them, when
    // an element naming the replaced joint cannot name the new one's kind; and,
    // with the joint as the refusal's subject, for the joint's name and
    // properties and for an end that is not where it must be. The optional note
    // reports a change of units in a coordinate coupling using the replaced joint.
    [[nodiscard]] std::expected<std::optional<vehicle_project::ElementReference>,
                                SubjectEditRefusal>
    SetRigidBodyAttachment(const std::string& body_name,
                           const RigidBodyAttachmentChoice& attachment,
                           std::optional<Title>* note = nullptr);

    // Removes the selected element or instance and its dependent elements. The
    // preview and confirmation use one plan for this subject at the current revision.
    [[nodiscard]] std::expected<std::vector<vehicle_project::ElementReference>, SubjectEditRefusal>
    RemoveSubject(const PropertySubject& subject);
    [[nodiscard]] std::expected<RemovalConsequences, SubjectEditRefusal> CollectRemovalConsequences(
        const PropertySubject& subject) const;

    void SelectLibraryIrregularity(std::optional<std::string> identifier);
    void SelectIrregularitySpectrum(vehicle_project::TrackIrregularitySpectrum spectrum);
    void ImportIrregularity(configuration::TrackIrregularityData data);
    // Checks and plots share the same generated field while its parameters match.
    [[nodiscard]] std::shared_ptr<const configuration::SpatialField> ResolveIrregularityField();
    [[nodiscard]] static VehicleProjectEditingSession OpenTemplate(
        const vehicle_project::VehicleProjectFileLocation& file,
        const std::filesystem::path& data_root);

    // Returns to the project before the most recent step of the undo history
    // and moves that step to the redo history. Return the selection at its
    // restored address, including an object restored after deletion.
    //
    // Throws std::logic_error when there is no step to undo.
    std::optional<PropertySubject> Undo(std::optional<PropertySubject> selected = {});

    // Repeats the most recently undone step.
    //
    // Throws std::logic_error when there is no step to redo.
    std::optional<PropertySubject> Redo(std::optional<PropertySubject> selected = {});

    // Writes the project to the file the session is associated with, and
    // marks the current state saved. Publishing an import under a new path advances the revision.
    //
    // Throws std::logic_error when the session has no file, and what writing
    // throws when the file cannot be written (WriteVehicleProjectFile); either
    // way nothing changes.
    void SaveVehicleProject();

    // Saves the project as the project named `file.name` in `file.directory`:
    // the project is written with the vehicle definition's vehicle_name and
    // mechanical_definition_identifier set to that name, replacing a project
    // file of that name, and only once it has been written do the two names
    // become those of the current project and of every project in the undo
    // and redo history. No step is added, so can_undo and can_redo stay as
    // they were; the revision increases by one when the names or manifest path change. The
    // session is then associated with the file and its state is saved.
    // Nothing else is renamed or rewritten.
    //
    // Throws what writing throws (WriteVehicleProjectFile), an unacceptable
    // name included, leaving the project, its names, the history, the
    // revision and the association as they were.
    void SaveVehicleProjectAs(const vehicle_project::VehicleProjectFileLocation& file);

    // Write the checked revision and its imported samples into a new directory.
    // A refusal leaves no snapshot. Freezing preserves the file association and edit history.
    [[nodiscard]] std::expected<vehicle_project::VehicleProjectFileLocation, MechanicalCheckMessage>
    FreezeProject(const std::filesystem::path& directory);

    // Checks the current project (vehicle_project_mechanical_check_report.h).
    // The most recent mechanically valid revision supplies the preview, independently
    // of simulation timing and integration settings.
    [[nodiscard]] MechanicalCheckReport CheckMechanics();

    // The initialized system of the last successful mechanical check. A running caller
    // can retain this snapshot while the session moves to another mechanical revision.
    [[nodiscard]] std::shared_ptr<const vehicle_project::AssembledVehicleProject> checked_assembly()
        const {
        return preview_ && preview_->project_revision == revision_ ? checked_assembly_ : nullptr;
    }

    // The last mechanically valid preview, if available.
    [[nodiscard]] const std::optional<VehicleProjectPreview>& preview() const { return preview_; }

  private:
    // Numbers stated to nine decimals pass for exact ones: metres, radians, or these per second.
    // A check tells of a start that misses its constraints by more, or is changed by more to
    // meet them, and CloseStartOnConstraints closes such a start.
    static constexpr double kStartCorrectionWorthTelling = 1e-9;
    struct ClosedStart {
        vehicle_project::VehicleProject project;
        std::vector<configuration::StartChange> changes;
    };
    [[nodiscard]] ClosedStart CloseStart(const configuration::HeldAtStart& held) const;
    struct PreparedRemoval {
        PropertySubject subject;
        vehicle_project::VehicleProject project;
        RemovalConsequences consequences;
    };
    mutable std::optional<PreparedRemoval> prepared_removal_;
    MechanicalCheckReport CheckMechanicalModel();
    const track_geometry::TrackGeometry& ProjectLine();
    struct GeneratedField {
        vehicle_project::ProjectSpectrum parameters;
        std::shared_ptr<const configuration::SpatialField> field;
    };
    std::optional<GeneratedField> generated_field_;
    // Returns whether publishing the package changed the stored manifest reference.
    bool WriteProjectWithImports(vehicle_project::VehicleProject& project,
                                 const std::filesystem::path& file);
    void WriteImportedPackage(const std::filesystem::path& reference,
                              const std::filesystem::path& manifest) const;
    void SetIrregularity(vehicle_project::ProjectIrregularity source);
    void LocateImportedManifest(const std::filesystem::path& directory);
    std::filesystem::path data_root_;
    struct ResolvedSamples {
        explicit ResolvedSamples(configuration::TrackIrregularityData samples);
        configuration::TrackIrregularityData data;
        std::shared_ptr<const configuration::SpatialField> field;
    };
    using ImportOrigin = std::variant<std::filesystem::path, std::shared_ptr<const ResolvedSamples>>;
    std::map<std::filesystem::path, ImportOrigin> import_origins_;
    std::shared_ptr<const configuration::SpatialField> file_field_;

    struct SelectionChange {
        std::optional<PropertySubject> before;
        std::optional<PropertySubject> after;
    };
    template <class Edit>
    auto EditModel(const std::string& owner, bool preserves_mechanics, Edit edit,
                   std::optional<SelectionChange> rename = {});

    // Makes an accepted edit's project the current one: one undo step, an
    // empty redo history and a new revision.
    void AdoptEdit(vehicle_project::VehicleProject edited, bool preserves_mechanics = false,
                   std::optional<SelectionChange> selection = {});
    std::expected<PropertySubject, SubjectEditRefusal> RenameSubsystem(
        const InstanceSubject& subject, const std::string& name);
    void AdvanceRevision(bool preserves_mechanics);

    struct HistoryStep {
        vehicle_project::VehicleProject project;
        bool preserves_mechanics;
        std::optional<SelectionChange> selection;
    };
    void RestoreMethodParameters(configuration::IntegrationMethod& selected) const;
    std::optional<PropertySubject> RestoreHistory(bool undo, std::optional<PropertySubject> selected);

    std::optional<std::filesystem::path> source_file_;
    bool model_only_{false};
    vehicle_project::VehicleProject project_;
    std::optional<vehicle_project::VehicleProjectFileLocation> associated_file_;
    // Whole-project snapshots, the most recent last: the project before each
    // step that can be undone, and the project after each step that can be
    // redone.
    std::vector<HistoryStep> undo_snapshots_;
    std::vector<HistoryStep> redo_snapshots_;
    // Where in the history the saved state is: the number of undo snapshots
    // while it is the current project. Absent once an edit has discarded the
    // redo history it was in.
    std::optional<std::size_t> saved_state_position_{0};
    std::uint64_t revision_{0};
    std::optional<VehicleProjectPreview> preview_;
    // Edits confined to appearance or simulation settings preserve the mechanical model.
    std::optional<MechanicalCheckReport> mechanical_check_;
    std::shared_ptr<const vehicle_project::AssembledVehicleProject> checked_assembly_;
    std::optional<track_geometry::TrackGeometry> compiled_line_;
};

}  // namespace orvd::vehicle_project_editing
