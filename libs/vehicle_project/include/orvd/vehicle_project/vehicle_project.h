#pragma once

#include <Eigen/Geometry>
#include <filesystem>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/configuration/track_geometry_record.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/visual_definition.h"

// The document a graphical modelling tool edits for one rail vehicle, and
// saves as one project file (vehicle_project_file_reading_and_writing.h).
//
// A project holds:
// - the vehicle's mechanical definition and, once provided, its wheel-rail
//   contact record, which are what the solver side receives, through
//   generate_assembly_inputs_from_vehicle_project.h;
// - the magnitude of the gravitational acceleration the vehicle is checked
//   under, once someone has stated it;
// - the line geometry, track cross section and layout station for a track-referenced project;
// - named initial body, joint, force and carrier states, visual parts and element groups.
//
// Like the vehicle definition it carries, this is deliberately a mutable value
// record: a caller may build any part of it directly and edit it in place.
// Nothing here keeps a reference to a project, and nothing generated from one
// refers back to it. The parts this library owns are checked when the caller
// asks for it (vehicle_project_invariants.h), not on every assignment, and
// neither writing nor reading a project file checks them: an unfinished
// project is saved and reopened as it is.

namespace orvd::vehicle_project {

enum class InitialStateReferenceFrame { kWorld, kTrack };

struct FreeBodyInitialState {
    std::string body_name;
    Eigen::Vector3d position_meters{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation_reference_from_body{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second{
        Eigen::Vector3d::Zero()};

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

    bool operator==(const RailProfileVerticalDatum&) const = default;
};

struct ProjectContactRecord {
    configuration::VehicleContactRecord definition;
    RailProfileVerticalDatum rail_profile_vertical_datum{};
};

struct LibraryIrregularity {
    std::string identifier;
    bool operator==(const LibraryIrregularity&) const = default;
};

struct ImportedIrregularity {
    std::filesystem::path manifest_path;  // Relative to the project file.
    bool operator==(const ImportedIrregularity&) const = default;
};
using ProjectIrregularity = std::variant<std::monostate, LibraryIrregularity, ImportedIrregularity>;

// The layout station is an initial condition present exactly when the project has a track.
struct ProjectTrack {
    configuration::TrackGeometryRecord geometry;
    configuration::TrackCrossSection cross_section;
    double vehicle_layout_reference_track_station_meters{};
    ProjectIrregularity irregularity{};

    bool operator==(const ProjectTrack&) const = default;
};

struct ProjectInitialState {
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

    // The top level of the grouping tree.
    std::vector<ElementGroup> element_groups{};

    std::optional<VisualDefinition> visual_definition{};

    [[nodiscard]] InitialStateReferenceFrame reference_frame() const {
        return track ? InitialStateReferenceFrame::kTrack : InitialStateReferenceFrame::kWorld;
    }
};

}  // namespace orvd::vehicle_project
