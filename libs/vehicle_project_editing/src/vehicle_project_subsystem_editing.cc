#include <algorithm>
#include <cmath>

#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "vehicle_project_element_references.h"
#include "vehicle_project_element_removal.h"
#include "vehicle_project_orientation_property_values.h"

namespace orvd::vehicle_project_editing {
namespace {

using namespace vehicle_project;
using VectorOverride = std::array<std::optional<double>, 3>;

SubsystemInstance& DirectInstance(VehicleProject& project, std::string_view name) {
    auto found = std::ranges::find(project.subsystems, name, &SubsystemInstance::name);
    if (found == project.subsystems.end())
        throw std::invalid_argument("unknown local subsystem instance '" + std::string(name) + "'");
    return *found;
}

struct InstanceTarget {
    InstanceTarget(VehicleProject& project, const ElementReference& element)
        : rows(DirectInstance(project, element.name.substr(0, element.name.find('/')))
                   .initial_values),
          kind(element.kind),
          target(element.name.substr(element.name.find('/') + 1)) {}

    bool Matches(const SubsystemInitialOverride& row) const {
        return row.kind == kind && row.target == target;
    }

    InitialPropertyOverride& Property(std::string_view name, std::optional<std::size_t> component) {
        SubsystemInitialOverride* first_row = nullptr;
        InitialPropertyOverride* first_field = nullptr;
        for (auto& row : rows) {
            if (!Matches(row))
                continue;
            if (!first_row)
                first_row = &row;
            for (auto& field : row.properties) {
                if (field.property != name)
                    continue;
                if (!component || std::get<VectorOverride>(field.value)[*component])
                    return field;
                if (!first_field)
                    first_field = &field;
            }
        }
        if (first_field)
            return *first_field;
        if (!first_row)
            first_row = &rows.emplace_back(kind, target, std::vector<InitialPropertyOverride>{});
        return first_row->properties.emplace_back(std::string(name), VectorOverride{});
    }

    std::vector<SubsystemInitialOverride>& rows;
    ElementKind kind;
    std::string target;
};

std::string_view InitialField(std::string_view property) {
    return property.substr(std::string_view("initial_state.").size());
}

std::string_view ConflictingWheelProperty(
    const configuration::VehicleWheelContactConfiguration& root,
    const configuration::VehicleWheelContactConfiguration& incoming,
    const std::filesystem::path& data_root) {
    if (root.profile.profile_identifier != incoming.profile.profile_identifier)
        return "profile.profile_identifier";
    if (std::filesystem::weakly_canonical(data_root / root.profile.profile_path) !=
        std::filesystem::weakly_canonical(data_root / incoming.profile.profile_path))
        return "profile.profile_path";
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

std::expected<PropertySubject, SubjectEditRefusal> VehicleProjectEditingSession::SetInitialOverride(
    const ElementReference& element, std::string_view property, const PropertyValue& value,
    std::optional<std::size_t> component) {
    const auto readings = ReadSubjectProperties(project_, element);
    const auto field = std::ranges::find_if(
        readings, [&](const auto& reading) { return reading.description.name == property; });
    const auto refuse = [&](std::string reason) {
        return std::unexpected(
            SubjectEditRefusal{element, std::string(property), std::move(reason)});
    };
    if (field == readings.end() || field->overridden.empty())
        return refuse("the referenced definition is read-only");

    auto edited = project_;
    InstanceTarget target(edited, element);
    if (field->description.value_kind == PropertyValueKind::kRotation) {
        auto rotation =
            internal::RotationGivenByEdit(property, std::get<PropertyOrientation>(value));
        if (!rotation)
            return refuse(rotation.error());
        target.Property(InitialField(property), {}).value = Eigen::Quaterniond(*rotation);
    } else {
        const auto* number = std::get_if<double>(&value);
        if (!number || !std::isfinite(*number))
            return refuse("the initial value must be a finite number");
        if (component) {
            auto& field_value = target.Property(InitialField(property), component).value;
            std::get<VectorOverride>(field_value).at(*component) = *number;
        } else {
            target.Property(InitialField(property), {}).value = *number;
        }
    }
    AdoptEdit(std::move(edited));
    return element;
}

void VehicleProjectEditingSession::ClearInitialOverride(const ElementReference& element,
                                                        std::string_view property,
                                                        std::optional<std::size_t> component) {
    auto edited = project_;
    InstanceTarget target(edited, element);
    const auto name = InitialField(property);
    std::erase_if(target.rows, [&](SubsystemInitialOverride& row) {
        if (!target.Matches(row))
            return false;
        std::erase_if(row.properties, [&](InitialPropertyOverride& field) {
            if (field.property != name)
                return false;
            if (!component)
                return true;
            auto& axes = std::get<VectorOverride>(field.value);
            axes.at(*component).reset();
            return std::ranges::none_of(axes, [](const auto& axis) { return axis.has_value(); });
        });
        return row.properties.empty();
    });
    AdoptEdit(std::move(edited));
}

void VehicleProjectEditingSession::ClearOverrideTarget(const InstanceSubject& instance,
                                                       ElementKind kind,
                                                       const std::string& target) {
    auto edited = project_;
    auto& rows = DirectInstance(edited, instance.path).initial_values;
    std::erase_if(rows, [&](const auto& row) { return row.kind == kind && row.target == target; });
    AdoptEdit(std::move(edited));
}

VehicleProjectEditingSession::VehicleProjectEditingSession(
    ProjectDocument definition, std::filesystem::path definition_file,
    std::filesystem::path data_root)
    : data_root_(std::move(data_root)),
      definition_file_(DefinitionFile{std::move(definition_file),
                                      std::exchange(definition.run, std::nullopt)}),
      project_(EditableProject(std::move(definition))) {}

std::filesystem::path VehicleProjectEditingSession::DocumentPath() const {
    if (definition_file_)
        return definition_file_->path;
    return associated_file_ ? VehicleProjectFilePath(*associated_file_) : std::filesystem::path{};
}

void VehicleProjectEditingSession::WriteDefinitionCopy(const std::filesystem::path& file) const {
    WriteProjectDocument({ProjectModel(project_), definition_file_->run, project_.file_sources},
                         file);
}

void VehicleProjectEditingSession::RedirectDefinition(
    const std::filesystem::path& original, const std::filesystem::path& copy) {
    auto edited = project_;
    if (RedirectSubsystemDefinition(edited, original, copy, data_root_))
        AdoptEdit(std::move(edited));
}

void VehicleProjectEditingSession::RefreshDefinition(const std::filesystem::path& saved_file) {
    auto references = [&](const VehicleProject& project) {
        bool used = false;
        VisitSubsystemInstances(project, [&](const SubsystemInstance& instance, const auto&) {
            used = used || SubsystemDefinitionPath(instance.definition, data_root_) == saved_file;
        });
        return used;
    };
    for (auto* history : {&undo_snapshots_, &redo_snapshots_})
        for (auto& step : *history)
            step.reload_definitions = step.reload_definitions || references(step.project);
    if (references(project_)) {
        ReloadSubsystemDefinitions(project_, DocumentPath(), data_root_);
        AdvanceRevision(false);
    }
}

std::expected<AddedSubsystem, SubjectEditRefusal> VehicleProjectEditingSession::AddSubsystem(
    std::string name, ProjectFileReference definition) {
    auto edited = project_;
    const auto root = DocumentPath();
    if (!definition.data_file && definition.path.is_relative())
        definition.path = std::filesystem::absolute(root.parent_path() / definition.path);
    const auto defaults = AppendSubsystemFromFile(edited, name, std::move(definition), root, data_root_,
                                                  !definition_file_);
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
            const std::string field(ConflictingWheelProperty(*wheel, source.parameters->wheel, data_root_));
            if (!field.empty())
                return std::unexpected(SubjectEditRefusal{
                    InstanceSubject{source.instance_path}, field,
                    "Instance '" + source.instance_path + "': wheel property '" + field +
                    "' differs from the root setting. 实例 " + source.instance_path +
                    " 的车轮属性 " + field + " 与根设置不同。"});
        }
    }
    AdoptEdit(std::move(edited));
    return AddedSubsystem{{std::move(name)}, adopted};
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
    DirectInstance(edited, subject.path).name = name;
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
    std::erase_if(edited.subsystems,
                  [&](const auto& instance) { return instance.name == subject.path; });
    AdoptEdit(std::move(edited));
    return removed;
}

}  // namespace orvd::vehicle_project_editing
