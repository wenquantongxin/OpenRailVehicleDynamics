#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"

#include <algorithm>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "project_startup_record_location.h"
#include "simulation_settings_editing.h"
#include "vehicle_project_body_geometry.h"
#include "vehicle_project_element_creation.h"
#include "vehicle_project_element_name_spaces.h"
#include "vehicle_project_element_property_assignment.h"
#include "vehicle_project_element_removal.h"
#include "vehicle_project_irregularity_channels.h"
#include "vehicle_project_preview_computation.h"
#include "vehicle_project_rigid_body_attachment_changes.h"
#include "vehicle_project_sequence_operations.h"
#include "vehicle_project_settings_property_assignment.h"
#include "vehicle_project_settings_property_tables.h"
#include "vehicle_project_spectrum_editing.h"
#include "vehicle_project_track_profile_operations.h"

namespace orvd::vehicle_project_editing {

using vehicle_project::ElementReference;

namespace {

MechanicalCheckMessage LocateRecord(const configuration::internal::RecordLocation& record,
                                    const char* reason) {
    for (const auto settings : kProjectSettings) {
        const bool owns_record =
            internal::VisitProjectSettings(settings, [&]<typename Records>(Records) {
                return record.record_type == typeid(typename Records::Record);
            });
        if (owns_record && std::ranges::contains(DescribeSettingsProperties(settings),
                                                 record.field_name, &PropertyDescription::name))
            return {settings, record.field_name, reason};
    }
    for (const auto kind : vehicle_project::kElementKinds) {
        const auto location = vehicle_project::VisitElementKind(
            kind, [&]<typename Kind>(Kind) -> std::optional<MechanicalCheckMessage> {
                bool initial = false;
                if constexpr (vehicle_project::KindWithInitialRecord<Kind>) {
                    initial = record.record_type == typeid(typename Kind::InitialRecord);
                }
                if (!initial && record.record_type != typeid(typename Kind::Record)) {
                    return std::nullopt;
                }
                MechanicalCheckMessage refusal{
                    .subject = ElementReference{kind, record.record_name}, .reason = reason};
                if (!record.field_name.empty()) {
                    refusal.property_name =
                        initial ? "initial_state." + record.field_name : record.field_name;
                }
                return refusal;
            });
        if (location) {
            return *location;
        }
    }
    return {.reason = reason};
}

MechanicalCheckMessage LocateRefusal(const vehicle_project::VehicleProject& project,
                                     const std::exception& error) {
    if (const auto* gauge = dynamic_cast<const wheel_rail_contact::RailGaugeError*>(&error)) {
        using Field = wheel_rail_contact::RailGaugeField;
        const char* property = nullptr;
        switch (gauge->field) {
            case Field::kGauge:
                property = "track_gauge_meters";
                break;
            case Field::kMeasuringDepth:
                property = "gauge_measuring_depth_meters";
                break;
            case Field::kCant:
                property = "rail_cant_radians";
                break;
            case Field::kProfile:
                property = "rail_profile.profile_identifier";
                break;
        }
        return {ProjectSettings::kTrackCrossSection, property, error.what()};
    }
    if (const auto* geometry =
            dynamic_cast<const track_geometry::TrackGeometryValidationError*>(&error)) {
        return internal::LocateTrackGeometryRefusal(project.track->geometry, *geometry);
    }
    if (const auto* record = dynamic_cast<const configuration::internal::RecordLocation*>(&error)) {
        return LocateRecord(
            vehicle_project::internal::ProjectSourceOfStartupField(project, *record), error.what());
    }
    return {.reason = error.what()};
}

// The names a project saved as `name` carries: its vehicle name and its
// mechanical definition identifier.
void GiveProjectNames(vehicle_project::VehicleProject& project, const std::string& name) {
    project.vehicle_definition.vehicle_name = name;
    project.vehicle_definition.mechanical_definition_identifier = name;
}

// Check a shape after all the fields of an edit have been assigned. A
// cylinder creation can, for example, move both endpoints together.
std::expected<ElementReference, SubjectEditRefusal> ValidateEditedElement(
    const vehicle_project::VehicleProject& project, const ElementReference& element,
    std::optional<std::string> property_name) {
    return vehicle_project::VisitElementKind(
        element.kind,
        [&]<typename KindRecords>(
            KindRecords) -> std::expected<ElementReference, SubjectEditRefusal> {
            if constexpr (requires(const typename KindRecords::Record& record) {
                              RequireValidVisualPart(record);
                          }) {
                try {
                    RequireValidVisualPart(
                        *vehicle_project::FindElementRecord<KindRecords>(project, element.name));
                } catch (const std::invalid_argument& failure) {
                    return std::unexpected(
                        SubjectEditRefusal{element, property_name, failure.what()});
                }
            }
            return element;
        });
}

std::pair<std::string, std::string> OwnerAndName(const std::string& address) {
    const auto separator = address.rfind('/');
    if (separator == std::string::npos)
        return {{}, address};
    return {address.substr(0, separator), address.substr(separator + 1)};
}

void Qualify(ElementReference& element, const std::string& owner) {
    element.name = vehicle_project::SubsystemObjectAddress(owner, element.name);
}

void Qualify(std::optional<ElementReference>& element, const std::string& owner) {
    if (element)
        Qualify(*element, owner);
}

}  // namespace

VehicleProjectEditingSession::VehicleProjectEditingSession(vehicle_project::VehicleProject project,
                                                           std::filesystem::path data_root)
    : data_root_(std::move(data_root)), project_(std::move(project)) {}

VehicleProjectEditingSession::VehicleProjectEditingSession(
    vehicle_project::VehicleProject project,
    vehicle_project::VehicleProjectFileLocation associated_file, std::filesystem::path data_root)
    : VehicleProjectEditingSession(std::move(project), std::move(data_root)) {
    LocateImportedManifest(associated_file.directory);
    associated_file_ = std::move(associated_file);
}

template <class Edit>
auto VehicleProjectEditingSession::EditModel(const std::string& owner, bool preserves_mechanics,
                                             Edit edit) {
    auto edited = project_;
    if (owner.empty()) {
        auto result = edit(edited);
        if (result)
            AdoptEdit(std::move(edited), preserves_mechanics);
        return result;
    }

    auto& model = vehicle_project::SubsystemInstanceAt(edited.subsystems, owner).model;
    const bool had_initial = model.initial_state.has_value();
    auto local = vehicle_project::EditableProject({std::move(model), {}, {}});
    auto result = edit(local);
    if (!result) {
        Qualify(std::get<ElementReference>(result.error().subject), owner);
        return result;
    }
    if (preserves_mechanics) {
        const auto& before = vehicle_project::SubsystemInstanceAt(project_.subsystems, owner).model;
        internal::RestoreDefaultCubes(before.visual_definition, local);
    }
    model = vehicle_project::ProjectModel(local);
    if (!had_initial && local.initial_state == vehicle_project::ProjectInitialState{})
        model.initial_state.reset();
    Qualify(*result, owner);
    AdoptEdit(std::move(edited), preserves_mechanics);
    return result;
}

std::expected<PropertySubject, SubjectEditRefusal> VehicleProjectEditingSession::SetSubjectProperty(
    const PropertySubject& subject, std::string_view property_name, const PropertyValue& value) {
    const auto* element = std::get_if<ElementReference>(&subject);
    if (const auto* instance = std::get_if<InstanceSubject>(&subject)) {
        if (property_name == "name" && !instance->path.contains('/'))
            return RenameSubsystem(*instance, std::get<ElementOwnName>(value).name);
        return std::unexpected(SubjectEditRefusal{subject, std::string(property_name),
                                                  "only direct instances can be renamed"});
    }
    if (const auto* settings = std::get_if<ProjectSettings>(&subject)) {
        auto edited = project_;
        const auto changed =
            internal::AssignSettingsProperty(edited, *settings, property_name, value);
        if (!changed)
            return std::unexpected(changed.error());
        if (*changed)
            AdoptEdit(std::move(edited), *settings == ProjectSettings::kSimulationSettings);
        return subject;
    }
    if (element) {
        const auto [owner, name] = OwnerAndName(element->name);
        if (!owner.empty() && std::holds_alternative<ElementOwnName>(value))
            return std::unexpected(SubjectEditRefusal{subject, std::string(property_name),
                                                      "only local elements can be renamed"});
        const ElementReference local{element->kind, name};
        return EditModel(owner, internal::IsVisualPart(local.kind), [&](auto& model) {
            return internal::AssignElementProperty(model, local, property_name, value)
                .and_then([&](const ElementReference& result) {
                    return ValidateEditedElement(model, result, std::string(property_name));
                });
        });
    }
    auto edited = project_;
    auto assigned = internal::AssignSequenceRowProperty(
        edited, std::get<SequenceSubject>(subject), property_name, value);
    if (assigned)
        AdoptEdit(std::move(edited));
    return assigned;
}

std::expected<ElementReference, SubjectEditRefusal> VehicleProjectEditingSession::AddElement(
    vehicle_project::ElementKind kind, const std::string& name,
    const PropertyValuesByName& properties, const std::string& owner) {
    if (auto reason = internal::RefuseCreationWithoutAttachment(kind)) {
        return std::unexpected(SubjectEditRefusal{
            ElementReference{kind, vehicle_project::SubsystemObjectAddress(owner, name)},
            std::nullopt, std::move(*reason)});
    }
    return EditModel(owner, internal::IsVisualPart(kind), [&](auto& model) {
        return internal::CreateElement(model, kind, name, properties)
            .and_then([&](const ElementReference& element) {
                return ValidateEditedElement(model, element, std::nullopt);
            });
    });
}

std::expected<ElementReference, SubjectEditRefusal> VehicleProjectEditingSession::AddRigidBody(
    const std::string& name, const PropertyValuesByName& properties,
    const RigidBodyAttachmentChoice& attachment, const std::string& owner) {
    return EditModel(owner, false, [&](auto& model) {
        return internal::CreateRigidBodyWithAttachment(model, name, properties, attachment);
    });
}

std::expected<std::optional<ElementReference>, SubjectEditRefusal>
VehicleProjectEditingSession::SetRigidBodyAttachment(const std::string& body_name,
                                                     const RigidBodyAttachmentChoice& attachment) {
    const auto [owner, name] = OwnerAndName(body_name);
    return EditModel(owner, false, [&](auto& model) {
        return internal::ChangeRigidBodyAttachment(model, name, attachment);
    });
}

std::expected<std::vector<ElementReference>, SubjectEditRefusal>
VehicleProjectEditingSession::RemoveElement(const ElementReference& element) {
    std::expected<std::vector<ElementReference>, SubjectEditRefusal> removed =
        internal::CollectElementsRemovedWith(project_, element);
    if (removed.has_value()) {
        vehicle_project::VehicleProject edited = project_;
        internal::RemoveElements(edited, *removed);
        AdoptEdit(std::move(edited), internal::IsVisualPart(element.kind));
    }
    return removed;
}

std::expected<RemovalConsequences, SubjectEditRefusal>
VehicleProjectEditingSession::CollectRemovalConsequences(const ElementReference& element) const {
    auto removed = internal::CollectElementsRemovedWith(project_, element);
    if (!removed.has_value()) {
        return std::unexpected(std::move(removed.error()));
    }
    vehicle_project::VehicleProject edited = project_;
    internal::RemoveElements(edited, *removed);
    RemovalConsequences consequences{.removed_elements = std::move(*removed)};
    if (internal::RestoreDefaultCubes(project_.visual_definition, edited)) {
        consequences.note =
            Title{.en = "The body will regain its default cube.", .zh = "刚体将恢复默认立方体。"};
    }
    return consequences;
}

void VehicleProjectEditingSession::AdvanceRevision(bool preserves_mechanics) {
    ++revision_;
    if (!preserves_mechanics) {
        mechanical_check_.reset();
        compiled_line_.reset();
        checked_assembly_.reset();
        file_field_.reset();
    } else if (mechanical_check_ && preview_ && preview_->project_revision == revision_ - 1) {
        preview_->project_revision = revision_;
    }
}

void VehicleProjectEditingSession::AdoptEdit(vehicle_project::VehicleProject edited,
                                             bool preserves_mechanics,
                                             std::optional<InstanceRename> rename) {
    internal::RestoreDefaultCubes(project_.visual_definition, edited);
    // The redo history goes, and with it the saved state when it lay there.
    if (saved_state_position_.has_value() && *saved_state_position_ > undo_snapshots_.size()) {
        saved_state_position_.reset();
    }
    undo_snapshots_.push_back({std::move(project_), preserves_mechanics, std::move(rename)});
    project_ = std::move(edited);
    redo_snapshots_.clear();
    AdvanceRevision(preserves_mechanics);
}

std::optional<VehicleProjectEditingSession::InstanceRename> VehicleProjectEditingSession::Undo() {
    if (undo_snapshots_.empty()) {
        throw std::logic_error("vehicle project editing: there is no step to undo");
    }
    HistoryStep& step = undo_snapshots_.back();
    redo_snapshots_.push_back({std::move(project_), step.preserves_mechanics, std::move(step.rename)});
    project_ = std::move(step.project);
    AdvanceRevision(step.preserves_mechanics);
    undo_snapshots_.pop_back();
    const auto& rename = redo_snapshots_.back().rename;
    return rename.transform([](const auto& names) { return InstanceRename{names.second, names.first}; });
}

std::optional<VehicleProjectEditingSession::InstanceRename> VehicleProjectEditingSession::Redo() {
    if (redo_snapshots_.empty()) {
        throw std::logic_error("vehicle project editing: there is no step to redo");
    }
    HistoryStep& step = redo_snapshots_.back();
    undo_snapshots_.push_back({std::move(project_), step.preserves_mechanics, std::move(step.rename)});
    project_ = std::move(step.project);
    AdvanceRevision(step.preserves_mechanics);
    redo_snapshots_.pop_back();
    return undo_snapshots_.back().rename;
}

std::expected<SequenceSubject, SubjectEditRefusal> VehicleProjectEditingSession::EditSequence(
    const SequenceSubject& table, std::size_t index, const SequenceEdit& edit) {
    auto edited = project_;
    auto selection = internal::EditSequenceRows(edited, table, index, edit);
    if (selection) {
        AdoptEdit(std::move(edited));
    }
    return selection;
}

const track_geometry::TrackGeometry& VehicleProjectEditingSession::ProjectLine() {
    if (!compiled_line_) {
        compiled_line_.emplace(configuration::BuildTrackGeometry(project_.track.value().geometry));
    }
    return *compiled_line_;
}

void VehicleProjectEditingSession::ReplaceTrackGeometry(
    configuration::TrackGeometryRecord geometry) {
    auto edited = project_;
    edited.track.value().geometry = std::move(geometry);
    AdoptEdit(std::move(edited));
}

void VehicleProjectEditingSession::ReplaceTrackCrossSection(
    configuration::TrackCrossSection section) {
    auto edited = project_;
    edited.track.value().cross_section = std::move(section);
    AdoptEdit(std::move(edited));
}

void VehicleProjectEditingSession::SaveVehicleProject() {
    if (!source_file_ && !associated_file_)
        throw std::logic_error(
            "vehicle project editing: the session has no vehicle project file to save to; save "
            "it as a named project first");
    if (model_only_) {
        vehicle_project::WriteProjectDocument({ProjectModel(project_), {}, project_.file_sources},
                                               *source_file_);
    } else if (WriteProjectWithImports(project_, DocumentPath())) {
        AdvanceRevision(false);
    }
    saved_state_position_ = undo_snapshots_.size();
}

void VehicleProjectEditingSession::SaveVehicleProjectAs(
    const vehicle_project::VehicleProjectFileLocation& file) {
    vehicle_project::VehicleProject renamed = project_;
    GiveProjectNames(renamed, file.name);
    const bool reference_changed = WriteProjectWithImports(renamed, VehicleProjectFilePath(file));
    // The names are the project's identity, not an edit: the whole history
    // takes them, and no step is added.
    if (reference_changed || project_.vehicle_definition.vehicle_name != file.name ||
        project_.vehicle_definition.mechanical_definition_identifier != file.name) {
        AdvanceRevision(false);
    }
    project_ = std::move(renamed);
    for (HistoryStep& snapshot : undo_snapshots_) {
        GiveProjectNames(snapshot.project, file.name);
    }
    for (HistoryStep& snapshot : redo_snapshots_) {
        GiveProjectNames(snapshot.project, file.name);
    }
    source_file_.reset();
    model_only_ = false;
    associated_file_ = file;
    saved_state_position_ = undo_snapshots_.size();
}

MechanicalCheckReport VehicleProjectEditingSession::CheckMechanics() {
    auto report = CheckMechanicalModel();
    report.coverage_statements.emplace_back(
        "Simulation timing, integration parameters and internal step budget.");
    try {
        configuration::RequireValidSimulationSettings(
            project_.simulation, internal::SeriesForceElementCount(project_) != 0);
    } catch (const configuration::SimulationSettingsError& error) {
        report.refusals.push_back({ProjectSettings::kSimulationSettings,
                                   std::string(internal::SimulationPropertyForField(error.field)),
                                   error.what()});
    }
    return report;
}

MechanicalCheckReport VehicleProjectEditingSession::CheckMechanicalModel() {
    MechanicalCheckReport report;
    try {
        vehicle_project::RequireVehicleProjectInvariants(project_);
    } catch (const std::exception& refusal) {
        report.refusals.push_back(LocateRefusal(project_, refusal));
    }
    const bool project_invariants_hold = report.refusals.empty();
    if (project_invariants_hold && mechanical_check_) {
        return *mechanical_check_;
    }
    checked_assembly_.reset();
    report.coverage_statements.emplace_back(
        "Model identifiers, references, groups, initial body and joint positions.");
    // Mechanical assembly can still be checked when an initial pose or group is invalid.
    // The declaration rules of a vehicle file come first, on the
    // definition assembly would receive, at the place it holds in a project
    // file; when they refuse, the assembly is not attempted.
    std::optional<vehicle_project::ProjectMechanicalDeclaration> declaration;
    try {
        declaration.emplace(project_);
    } catch (const std::exception& refusal) {
        report.refusals.push_back(LocateRefusal(project_, refusal));
    }
    std::optional<double> gravity;
    try {
        gravity = vehicle_project::RequireProjectGravity(project_);
    } catch (const std::invalid_argument& refusal) {
        report.refusals.push_back(LocateRefusal(project_, refusal));
    }
    const auto mechanical_step = report.refusals.size();
    if (declaration && gravity) {
        report.coverage_statements.emplace_back(
            "Multibody assembly: bodies, joints, force elements and gravity.");
        if (declaration->contact()) {
            report.coverage_statements.emplace_back(
                "Wheel-rail contact declarations: carriers and interfaces.");
        }
    }

    const track_geometry::TrackGeometry* line = nullptr;
    std::array<wheel_rail_contact::LaidRailProfile, 2> rails;
    std::shared_ptr<const configuration::SpatialField> irregularity;
    if (project_.track) {
        try {
            irregularity = ResolveIrregularityField();
            if (const auto* spectrum =
                    std::get_if<vehicle_project::ProjectSpectrum>(&project_.track->irregularity)) {
                for (auto& warning : vehicle_project::CollectProjectSpectrumWarnings(*spectrum))
                    report.warnings.push_back(
                        internal::LocateSpectrumMessage(warning, std::move(warning.reason)));
            }
        } catch (const track_irregularity::GenerationParameterError& failure) {
            report.refusals.push_back(internal::LocateSpectrumMessage(failure, failure.what()));
        } catch (const std::exception& failure) {
            ProjectSettings location = ProjectSettings::kIrregularity;
            if (const auto* series =
                    dynamic_cast<const configuration::IrregularityChannelLocation*>(&failure)) {
                location = internal::ChannelPage(series->channel).settings;
            }
            report.refusals.push_back({location, std::nullopt, failure.what()});
        }
        report.coverage_statements.emplace_back(
            "Track geometry and cross section: curvature, superelevation, vertical profile and "
            "rail layout.");
        try {
            line = &ProjectLine();
        } catch (const std::invalid_argument& refusal) {
            report.refusals.push_back(LocateRefusal(project_, refusal));
        }
        try {
            const auto& section = project_.track->cross_section;
            rails = {section.LayRail(wheel_rail_contact::WheelSide::kLeft),
                     section.LayRail(wheel_rail_contact::WheelSide::kRight)};
        } catch (const wheel_rail_contact::RailGaugeError& refusal) {
            report.refusals.push_back(LocateRefusal(project_, refusal));
        }
    }
    std::optional<MechanicalCheckMessage> missing_track;
    if (project_.contact_record) {
        try {
            vehicle_project::RequireTrackForContactStartup(project_);
        } catch (const std::invalid_argument& refusal) {
            missing_track = LocateRefusal(project_, refusal);
        }
    }
    std::optional<MechanicalCheckMessage> startup_refusal;
    std::unique_ptr<configuration::AssembledVehicleSystem> mechanical_draft;
    if (report.refusals.empty() && !missing_track) {
        report.coverage_statements.emplace_back(
            "Run assembly and initialization from the project's stated initial conditions.");
        try {
            checked_assembly_ = std::make_shared<vehicle_project::AssembledVehicleProject>(
                declaration->AssembleInitialState(line, irregularity));
        } catch (const std::exception& refusal) {
            startup_refusal = LocateRefusal(project_, refusal);
        }
    }
    if (!checked_assembly_ && declaration && gravity) {
        // An unfinished or unstartable project still gets its independent mechanical check.
        try {
            mechanical_draft = declaration->AssembleMechanics(*gravity);
        } catch (const std::exception& refusal) {
            report.refusals.insert(report.refusals.begin() + mechanical_step,
                                   LocateRefusal(project_, refusal));
        }
    }
    if (report.refusals.empty()) {
        const auto& system =
            checked_assembly_ ? checked_assembly_->vehicle_system() : *mechanical_draft;
        const auto& model = system.model();
        const auto draw = [&](const configuration::MechanicalAssemblyInput& input,
                              const Eigen::VectorXd& positions,
                              std::optional<std::array<double, 2>> range,
                              std::span<const configuration::ResolvedBodyPlacement> placements) {
            const auto contact = vehicle_project::RootContactSettings(project_);
            std::optional<internal::PreviewTrack> track;
            if (line) {
                track.emplace(*line, *project_.track, placements, rails,
                              contact ? &*contact : nullptr, irregularity.get());
            }
            return internal::ComputeVehicleProjectPreview(
                positions, range, input, contact ? &contact->wheel : nullptr, model, track, revision_);
        };
        try {
            if (checked_assembly_) {
                preview_ = draw(checked_assembly_->assembly_input(),
                                checked_assembly_->initial_context().generalized_positions(),
                                checked_assembly_->initial_track_station_range_meters(),
                                checked_assembly_->body_placements());
            } else {
                const auto placed = vehicle_project::PlaceProjectInitialState(project_, line);
                Eigen::VectorXd positions = Eigen::VectorXd::Zero(model.num_generalized_positions());
                configuration::CalcInitialGeneralizedPositions(
                    model, placed.mechanical.PositionsInWorld(), positions);
                preview_ = draw(placed.assembly_input, positions, placed.track_station_range_meters,
                                placed.body_placements);
            }
        } catch (const std::invalid_argument& refusal) {
            report.refusals.push_back(LocateRefusal(project_, refusal));
        }
    }
    if (startup_refusal && !std::ranges::contains(report.refusals, *startup_refusal))
        report.refusals.push_back(std::move(*startup_refusal));
    if (missing_track)
        report.refusals.push_back(std::move(*missing_track));
    // Group membership can depend on a visual part; recheck those invariants independently.
    if (project_invariants_hold) {
        mechanical_check_ = report;
    } else {
        mechanical_check_.reset();
    }
    return report;
}

}  // namespace orvd::vehicle_project_editing
