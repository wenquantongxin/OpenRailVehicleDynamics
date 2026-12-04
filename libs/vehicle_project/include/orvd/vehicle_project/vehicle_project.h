#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/configuration/track_geometry_record.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/vehicle_project/project_irregularity.h"
#include "orvd/vehicle_project/visual_definition.h"

// A project document contains a reusable model and optional root run settings.
// VehicleProject holds the editable root and its referenced definitions. Physical completeness is
// checked separately so that work in progress can be saved and reopened.

namespace orvd::vehicle_project {

enum class InitialStateReferenceFrame { kWorld, kTrack };

struct FreeBodyInitialState {
    std::string body_name;
    // World XYZ, or direct track station and lateral/vertical offsets in the frame at that station.
    Eigen::Vector3d position_meters{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation_reference_from_body{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second{
        Eigen::Vector3d::Zero()};

    [[nodiscard]] configuration::FreeBodyStartupState TrackStartupState() const;
    bool operator==(const FreeBodyInitialState&) const = default;
};

struct CarrierTargetSupportForces {
    std::string carrier_name;
    double left_support_force_newtons{};
    double right_support_force_newtons{};

    bool operator==(const CarrierTargetSupportForces&) const = default;
};

struct RailProfileVerticalDatum {
    std::string rail_profile_identifier;
    double offset_meters{};

    [[nodiscard]] static RailProfileVerticalDatum FromResolvedStartup(
        const configuration::ResolvedStartupState& state);

    bool operator==(const RailProfileVerticalDatum&) const = default;
};

struct ProjectContactRecord {
    configuration::VehicleContactRecord definition;
    RailProfileVerticalDatum rail_profile_vertical_datum{};
};

struct ProjectTrack {
    configuration::TrackGeometryRecord geometry;
    configuration::TrackCrossSection cross_section;
    ProjectIrregularity irregularity{};

    bool operator==(const ProjectTrack&) const = default;
};

struct ProjectInitialState {
    InitialStateReferenceFrame reference_frame{InitialStateReferenceFrame::kWorld};
    std::string load_condition_identifier{};
    std::vector<FreeBodyInitialState> free_bodies{};
    std::vector<configuration::RevoluteJointStartupState> revolute_joints{};
    std::vector<configuration::BallRpyJointStartupState> ball_rpy_joints{};
    std::vector<configuration::SeriesSpringViscousDamperForceState> series_spring_viscous_dampers{};
    std::vector<configuration::PointToPointSeriesSpringBilinearDamperForceState>
        point_to_point_series_spring_bilinear_dampers{};
    std::vector<configuration::TranslationalSpringDamperNominalForce>
        translational_spring_dampers{};
    std::vector<CarrierTargetSupportForces> contact_carriers{};

    [[nodiscard]] static ProjectInitialState FromResolvedStartup(
        const configuration::VehicleDefinition& vehicle,
        std::span<const configuration::VehicleContactCarrierDeclaration> carriers,
        const configuration::ResolvedStartupState& state);

    bool operator==(const ProjectInitialState&) const = default;
};

// Every kind of element a project contains: each element family of
// configuration::VehicleDefinition, named there by `name`, and the carriers and
// interfaces of the contact record's declaration, named by `carrier_name` and
// `interface_name`.
enum class ElementKind {
    kRigidBody,
    kFixedFrame,
    kRevoluteJoint,
    kBallRpyJoint,
    kWeldJoint,
    kTranslationalSpringDamper,
    kRollSpringDamperCouple,
    kSeriesSpringViscousDamper,
    kPointToPointSeriesSpringBilinearDamper,
    kSaturatedPiecewiseLinearDamper,
    kReferenceFrameLinearBushing,
    kPointToPointLinearSpringDamper,
    kPointToPointHystereticSpring,
    kContactCarrier,
    kContactInterface,
    kVisualBox,
    kVisualCylinder,
    kVisualSphere,
    kVisualAxes,
};

[[nodiscard]] constexpr ElementKind VisualPartKind(const VisualBox&) {
    return ElementKind::kVisualBox;
}

[[nodiscard]] constexpr ElementKind VisualPartKind(const VisualCylinder&) {
    return ElementKind::kVisualCylinder;
}

[[nodiscard]] constexpr ElementKind VisualPartKind(const VisualSphere&) {
    return ElementKind::kVisualSphere;
}

[[nodiscard]] constexpr ElementKind VisualPartKind(const VisualAxes&) {
    return ElementKind::kVisualAxes;
}

// One element, identified by its kind and by the name its declaring record
// gives it. A name alone does not identify an element: GZ18's contact carriers
// carry the names of their wheelset bodies, and IRW's contact interfaces those
// of their wheel bodies.
struct ElementReference {
    ElementKind kind{ElementKind::kRigidBody};
    std::string name;

    friend bool operator==(const ElementReference&, const ElementReference&) = default;
};

// One node of the grouping tree.
//
// A group only organises. It renames nothing, carries no pose and has no
// effect on what a project generates: its members keep their names and their
// places in the records that declare them. Groups nest to any depth, an
// element belongs to at most one group, and an element no group names is
// simply ungrouped.
struct ElementGroup {
    std::string name;
    std::vector<ElementReference> members{};
    std::vector<ElementGroup> subgroups{};
};

// A file reference keeps its base when the containing project is saved elsewhere.
struct ProjectFileReference {
    bool data_file;
    std::filesystem::path path;
};

struct InitialPropertyOverride {
    std::string property;
    std::variant<double, std::array<std::optional<double>, 3>, Eigen::Quaterniond> value;
};

struct SubsystemInitialOverride {
    ElementKind kind;
    std::string target;
    std::vector<InitialPropertyOverride> properties;
};

struct SubsystemDefinition;

struct SubsystemInstance {
    std::string name;
    ProjectFileReference definition;
    std::vector<SubsystemInitialOverride> initial_values;
    std::shared_ptr<const SubsystemDefinition> model;
};

struct SubsystemDefinition {
    configuration::VehicleDefinition vehicle_definition;
    std::optional<configuration::VehicleContactDeclaration> contact_declaration;
    std::optional<VisualDefinition> visual_definition;
    std::optional<ProjectInitialState> initial_state;
    std::vector<ElementGroup> element_groups;
    std::vector<SubsystemInstance> subsystems;
};

struct ProjectContactSettings {
    configuration::VehicleWheelContactConfiguration wheel;
    configuration::VehicleContactComputationSettings computation;
    RailProfileVerticalDatum rail_profile_vertical_datum;
};

struct ProjectRunSettings {
    double gravitational_acceleration_meters_per_second_squared;
    std::string load_condition_identifier;
    std::optional<ProjectTrack> track;
    std::optional<ProjectContactSettings> contact;
    configuration::SimulationSettings simulation;
};

struct ProjectFileSources;
struct ProjectDocument {
    SubsystemDefinition model;
    std::optional<ProjectRunSettings> run;
    std::shared_ptr<const ProjectFileSources> file_sources;
};

// Definitions with initial states appear in declaration-order preorder. Every row name is a
// full slash-separated object address.
struct ResolvedSubsystemInitialState {
    std::string instance_path;
    ProjectInitialState initial_state;
};

struct InitialOverrideBindingError : std::invalid_argument {
    InitialOverrideBindingError(const std::string& instance, ElementKind kind,
                                const std::string& target);
    std::string instance_path;
    ElementKind kind;
    std::string target;
};

// A draft can collect unbound targets while reading its other values. Assembly
// requires every target to bind and throws the first binding error.
[[nodiscard]] std::vector<ResolvedSubsystemInitialState> ResolveSubsystemInitialStates(
    const SubsystemDefinition& model, std::vector<InitialOverrideBindingError>* unresolved = nullptr);
[[nodiscard]] std::string SubsystemObjectAddress(const std::string& instance_path,
                                                 const std::string& relative_address);
[[nodiscard]] inline const SubsystemInstance& SubsystemInstanceAt(
    std::span<const SubsystemInstance> instances, std::string_view path) {
    const auto separator = path.find('/');
    const auto found =
        std::ranges::find(instances, path.substr(0, separator), &SubsystemInstance::name);
    if (found == instances.end())
        throw std::invalid_argument("unknown subsystem instance '" + std::string(path) + "'");
    if (separator == path.npos)
        return *found;
    return SubsystemInstanceAt(found->model->subsystems, path.substr(separator + 1));
}

// The root owns its local records; each descendant has an address in declaration order.
template <class Model, class Visitor>
void VisitSubsystemInstances(const Model& model, Visitor&& visit,
                             const std::string& parent_path = {}) {
    for (const auto& instance : model.subsystems) {
        const auto path = SubsystemObjectAddress(parent_path, instance.name);
        visit(instance, path);
        VisitSubsystemInstances(*instance.model, visit, path);
    }
}

// Parts belong to each instance. Shared definitions contribute one wheel section
// with all of its interface addresses. These views borrow the model they describe.
struct ProjectVisualInstance {
    std::string path;
    const SubsystemDefinition& model;
};

struct ProjectWheelSection {
    const SubsystemDefinition& definition;
    std::vector<std::string> interfaces;
};

struct ProjectVisuals {
    std::vector<ProjectVisualInstance> instances;
    std::vector<ProjectWheelSection> wheel_sections;
};

[[nodiscard]] ProjectVisuals CollectProjectVisuals(const SubsystemDefinition& model);
[[nodiscard]] std::string SerializeProjectVisuals(const ProjectVisuals& visuals);

[[nodiscard]] std::optional<std::string_view> ProjectLocalNameError(std::string_view name);

struct VehicleProject {
    // The complete mechanical content, in the form the vehicle definition
    // loader produces. While `contact_record` is present, the wheel-pair
    // station reference list of its mechanical track station layout is not
    // consulted: generation takes that list from the contact carriers, which
    // are the one place it is edited.
    configuration::VehicleDefinition vehicle_definition;

    // Absent until the contact record has been provided. Absence says nothing
    // about whether the vehicle runs in wheel-rail contact.
    std::optional<ProjectContactRecord> contact_record{};

    // The magnitude of the gravitational acceleration the vehicle is checked
    // under. Absent until someone states it, as a start-up state or a project
    // file does; checking passes it to the vehicle assembly, which is where it
    // is judged.
    std::optional<double> gravitational_acceleration_meters_per_second_squared{};

    std::optional<ProjectTrack> track{};
    ProjectInitialState initial_state{};
    configuration::SimulationSettings simulation;

    // The top level of the grouping tree.
    std::vector<ElementGroup> element_groups{};

    std::optional<VisualDefinition> visual_definition{};

    std::shared_ptr<const ProjectFileSources> file_sources{};
    // A draft can declare contact before run settings are supplied, or retain
    // a root's shared settings before any local contact has been declared.
    std::variant<std::monostate, configuration::VehicleContactDeclaration, ProjectContactSettings>
        unpaired_contact{};

    std::vector<SubsystemInstance> subsystems{};

    [[nodiscard]] InitialStateReferenceFrame reference_frame() const {
        return initial_state.reference_frame;
    }
};

template <class Project>
[[nodiscard]] auto* RootContactDeclaration(Project& project) {
    if (auto& record = project.contact_record)
        return &record->definition.declaration;
    return std::get_if<configuration::VehicleContactDeclaration>(&project.unpaired_contact);
}

// A root owns its run settings whether its contact carriers are declared here or in children.
// Editing needs references to the same fields used by checks, preview and publication.
namespace internal {
template <class Project, class Select>
auto* RootContactField(Project& project, Select select) {
    if (auto& record = project.contact_record)
        return select(record->definition, record->rail_profile_vertical_datum);
    auto* settings = std::get_if<ProjectContactSettings>(&project.unpaired_contact);
    return settings ? select(*settings, settings->rail_profile_vertical_datum) : nullptr;
}
}  // namespace internal

template <class Project>
[[nodiscard]] auto* RootWheelSettings(Project& project) {
    return internal::RootContactField(project, [](auto& parameters, auto&) { return &parameters.wheel; });
}

template <class Project>
[[nodiscard]] auto* RootContactComputation(Project& project) {
    return internal::RootContactField(project, [](auto& parameters, auto&) { return &parameters.computation; });
}

template <class Project>
[[nodiscard]] auto* RootRailDatum(Project& project) {
    return internal::RootContactField(project, [](auto&, auto& datum) { return &datum; });
}

// The editor changes the root. Each instance retains its referenced definition and overrides.
[[nodiscard]] VehicleProject EditableProject(ProjectDocument document);
[[nodiscard]] SubsystemDefinition ProjectModel(const VehicleProject& project);
[[nodiscard]] std::optional<ProjectContactSettings> RootContactSettings(const VehicleProject& project);
[[nodiscard]] ProjectRunSettings ProjectRun(const VehicleProject& project, double gravity);
[[nodiscard]] configuration::StartupWheelRailBinding StartupBindingFrom(const ProjectContactRecord& record);

}  // namespace orvd::vehicle_project
