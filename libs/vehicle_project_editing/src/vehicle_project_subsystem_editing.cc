#include <algorithm>

#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "vehicle_project_element_references.h"
#include "vehicle_project_element_removal.h"

namespace orvd::vehicle_project_editing {
namespace {

using namespace vehicle_project;

std::string_view ConflictingWheelProperty(
    const configuration::VehicleWheelContactConfiguration& root,
    const configuration::VehicleWheelContactConfiguration& incoming) {
    if (root.profile.identifier() != incoming.profile.identifier())
        return "profile.profile_identifier";
    if (root.profile != incoming.profile)
        return "profile";
    if (root.nominal_rolling_radius_meters != incoming.nominal_rolling_radius_meters)
        return "nominal_rolling_radius_meters";
    if (root.wheel_lateral_datum_magnitude_meters != incoming.wheel_lateral_datum_magnitude_meters)
        return "wheel_lateral_datum_magnitude_meters";
    return {};
}

void AdoptContactSettings(VehicleProject& project, const SubsystemContactDefaults& source) {
    const auto& [wheel, computation] = *source.parameters;
    if (auto* declaration = RootContactDeclaration(project)) {
        project.contact_record = ProjectContactRecord{
            {std::move(*declaration), wheel, computation}, *source.rail_datum};
        project.unpaired_contact = std::monostate{};
    } else {
        project.unpaired_contact = ProjectContactSettings{wheel, computation, *source.rail_datum};
    }
    if (project.initial_state.load_condition_identifier.empty())
        project.initial_state.load_condition_identifier = source.load_condition_identifier;
}

}  // namespace

VehicleProjectEditingSession::VehicleProjectEditingSession(
    ProjectDocument document, std::filesystem::path source_file, std::filesystem::path data_root)
    : data_root_(std::move(data_root)),
      source_file_(std::move(source_file)),
      model_only_(!document.run),
      project_(EditableProject(std::move(document))) {
    LocateImportedManifest(source_file_->parent_path());
}

std::filesystem::path VehicleProjectEditingSession::DocumentPath() const {
    if (source_file_)
        return *source_file_;
    return associated_file_ ? VehicleProjectFilePath(*associated_file_) : std::filesystem::path{};
}

std::expected<AddedSubsystem, SubjectEditRefusal> VehicleProjectEditingSession::AddSubsystem(
    const std::string& name, ProjectFileReference definition, const std::string& owner) {
    auto edited = project_;
    const auto root = DocumentPath();
    if (!definition.data_file && definition.path.is_relative())
        definition.path = std::filesystem::absolute(root.parent_path() / definition.path);
    const auto defaults = AppendSubsystemFromFile(edited, name, std::move(definition), data_root_,
                                                  !model_only_, owner);
    bool adopted = false;
    if (!RootWheelSettings(edited) && !defaults.empty()) {
        const auto first = std::ranges::find_if(defaults, [](const auto& source) {
            return source.parameters && source.rail_datum;
        });
        if (first == defaults.end()) {
            const auto& source = defaults.front();
            const std::string field = source.parameters ? "rail_profile_vertical_datum" : "wheel";
            return std::unexpected(SubjectEditRefusal{
                InstanceSubject{source.instance_path}, field, "Instance '" + source.instance_path +
                "' does not supply " + field + ". Add a definition with complete wheel-rail settings first. 实例 " +
                source.instance_path + " 未提供 " + field + "，请先添加带完整轮轨设置的定义。"});
        }
        AdoptContactSettings(edited, *first);
        adopted = true;
    }
    if (const auto* wheel = RootWheelSettings(edited)) {
        for (const auto& source : defaults) {
            if (!source.parameters)
                continue;
            const std::string field(ConflictingWheelProperty(*wheel, source.parameters->wheel));
            if (!field.empty())
                return std::unexpected(SubjectEditRefusal{
                    InstanceSubject{source.instance_path}, field,
                    "Instance '" + source.instance_path + "': wheel property '" + field +
                    "' differs from the root setting. 实例 " + source.instance_path +
                    " 的车轮属性 " + field + " 与根设置不同。"});
        }
    }
    AdoptEdit(std::move(edited));
    return AddedSubsystem{{SubsystemObjectAddress(owner, name)}, adopted};
}

std::expected<PropertySubject, SubjectEditRefusal> VehicleProjectEditingSession::RenameSubsystem(
    const InstanceSubject& subject, const std::string& name) {
    if (auto error = ProjectLocalNameError(name))
        return std::unexpected(SubjectEditRefusal{subject, "name", std::string(*error)});
    if (subject.path == name)
        return subject;
    auto edited = project_;
    if (std::ranges::find(edited.subsystems, name, &SubsystemInstance::name) !=
        edited.subsystems.end())
        return std::unexpected(
            SubjectEditRefusal{subject, "name", "duplicate subsystem instance '" + name + "'"});
    RenameSubsystemInstance(edited, subject.path, name);
    internal::RedirectSubsystemReferences(edited, subject.path, name);
    AdoptEdit(std::move(edited), false, InstanceRename{subject.path, name});
    return InstanceSubject{name};
}

RemovalConsequences VehicleProjectEditingSession::CollectSubsystemRemovalConsequences(
    const InstanceSubject& subject) const {
    RemovalConsequences result;
    for (const auto& dependent : internal::CollectSubsystemDependents(project_, subject.path)) {
        const auto removed = internal::CollectElementsRemovedWith(project_, dependent).value();
        for (const auto& element : removed)
            if (std::ranges::find(result.removed_elements, element) ==
                result.removed_elements.end())
                result.removed_elements.push_back(element);
    }
    return result;
}

std::vector<ElementReference> VehicleProjectEditingSession::RemoveSubsystem(
    const InstanceSubject& subject) {
    auto removed = CollectSubsystemRemovalConsequences(subject).removed_elements;
    auto edited = project_;
    internal::RemoveElements(edited, removed);
    EraseSubsystemInstance(edited, subject.path);
    AdoptEdit(std::move(edited));
    return removed;
}

}  // namespace orvd::vehicle_project_editing
