#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "orvd/forces/active_torque_couple_definition.h"
#include "orvd/forces/tyre_road_contact_definition.h"
#include "orvd/forces/vehicle_force_elements.h"
#include "orvd/multibody_constraints/frame_pair_constraint.h"
#include "orvd/multibody_model/multibody_model_handles.h"

// The mechanical description of a vehicle: the rigid bodies, the frames
// fixed to them or the world, and the relations that hold them together.
//
// This is a description, not a model. It says what exists and where; it does not
// say how the assembled model stores coordinates, which body the rigid tree will
// treat as inboard, or what the vehicle is standing on. A vehicle assembler
// turns one of these into a multibody model; nothing else is allowed to.
//
// Each pose and axis names its reference: a marker is expressed in its owner's
// coordinates, and a joint axis in the coordinates of its parent end.
//
// The inertia convention here is the single authoritative one: mass, the offset
// of the centre of mass from the body origin, and the inertia about the centre
// of mass. The multibody layer wants a unit inertia about the body origin
// instead; converting is the assembler's job, and the converted numbers are
// never written back into a record. Storing both would make it possible for a
// record to disagree with itself.
//
// This is deliberately a mutable value record. A C++ research workflow may
// construct one directly or load JSON and then edit it before assembly. The
// assembler reads that call-time value into a new model and retains no reference
// to it, so later edits do not alter a model that has already been finalized.
// JSON strictness describes only the file-to-record boundary; it is not a ban on
// explicit C++ modelling.

namespace orvd::configuration {

using multibody_model::kWorldFrameName;

inline bool IsWorldFrameName(std::string_view name) {
    return name == kWorldFrameName;
}

// One rigid body of the vehicle.
//
// A placeholder body — unit mass, unit inertia, no extent — is a legitimate
// member: it carries frames that force elements attach to, and it contributes
// its mass to the vehicle. It is described the same way as any other body, so
// nothing downstream has to know which bodies are placeholders.
struct VehicleRigidBodyDefinition {
    std::string name;

    // Whether the body moves freely with respect to the world.
    //
    // Stated, not inferred from the absence of joints. A free body is a relation
    // to the world in the same sense that a joint is a relation between two
    // bodies, and a record that merely omitted every joint would be describing
    // something it did not mean.
    bool moves_freely_in_world{false};

    double mass_kilograms{0.0};

    Eigen::Vector3d center_of_mass_in_body_frame_meters{Eigen::Vector3d::Zero()};

    // Ixx, Iyy, Izz about the centre of mass, expressed in the body frame.
    Eigen::Vector3d inertia_moments_about_center_of_mass_kilogram_square_meters{
        Eigen::Vector3d::Zero()};

    // The (x,y), (x,z), and (y,z) entries of the symmetric inertia matrix about
    // the centre of mass, expressed in the body frame. With h = I*w, these are
    // the conventional negative products, for example Ixy = -integral(x*y dm).
    Eigen::Vector3d inertia_products_about_center_of_mass_kilogram_square_meters{
        Eigen::Vector3d::Zero()};
};

// A marker fixed to a body or the world. The pose is expressed in its
// owner's coordinates; a world marker uses the world origin and axes.
struct VehicleFixedFrameDefinition {
    std::string name;
    std::string body_name;
    Eigen::Vector3d position_in_body_frame_meters{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d rotation_in_body_frame{Eigen::Matrix3d::Identity()};
};

// The origin stays at its zero position. The angle rotates the zero
// orientation about the stated parent axis. Frames may share an angle.
struct VehicleAngleDrivenFrameDefinition {
    std::string name;
    std::string parent_frame_name;
    Eigen::Vector3d zero_position_in_parent_frame_meters{Eigen::Vector3d::Zero()};
    Eigen::Matrix3d zero_rotation_in_parent_frame{Eigen::Matrix3d::Identity()};
    Eigen::Vector3d axis_in_parent_frame{Eigen::Vector3d::UnitZ()};
    std::string angle_channel_name;
};

// Joint ends name coordinates in a single namespace. A parent can name the
// world origin, a body origin or a marker. The child is carried by a body.
struct VehicleRevoluteJointDefinition {
    std::string name;
    std::string parent_frame_name;
    std::string child_frame_name;
    Eigen::Vector3d axis_in_parent_frame{Eigen::Vector3d::UnitY()};

    // Stated for every joint, including where it is zero. The multibody layer
    // demands a value, and a record that left it out would be handing that
    // decision to whichever default happened to be in force.
    double damping_newton_metre_seconds_per_radian{0.0};
};

// A three-coordinate rotational relation. The generalized positions are
// space-fixed XYZ roll-pitch-yaw angles, while the generalized velocities are
// the physical angular velocity of the child in the parent, expressed in the
// parent frame. This is the same typed distinction made by the public
// multibody boundary; the record does not flatten the two into one vector.
struct VehicleBallRpyJointDefinition {
    std::string name;
    std::string parent_frame_name;
    std::string child_frame_name;
    Eigen::Vector3d default_roll_pitch_yaw_angles_radians{
        Eigen::Vector3d::Zero()};
};

struct VehiclePrismaticJointDefinition {
    std::string name;
    std::string parent_frame_name;
    std::string child_frame_name;
    Eigen::Vector3d axis_in_parent_frame{Eigen::Vector3d::UnitZ()};
    double damping_newton_seconds_per_meter{0.0};
};

struct VehicleWeldJointDefinition {
    std::string name;
    std::string parent_frame_name;
    std::string child_frame_name;
};

// Each force law defines the direction of the load and any additional moment.
// Elements that name two frames specify which is the reference end.
//
// A nominal force — the preload a suspension element carries at rest — is not
// here. It belongs to a resolved start-up state, not to what the vehicle is, and
// is supplied per context.

// Frame names are local to a mechanical definition. Connections between
// subsystem instances use full object addresses.
template <class Parameters>
struct ForceElementDefinition {
    std::string name;
    std::string reference_frame_name;
    std::string opposite_frame_name;
    Parameters parameters{};
    std::size_t force_element_order{};
};

template <class Parameters>
struct SingleAxisForceElementDefinition {
    std::string name;
    std::string reference_frame_name;
    std::string opposite_frame_name;
    // "longitudinal", "lateral" or "vertical", in the reference frame.
    std::string axis;
    Parameters parameters{};
    std::size_t force_element_order{};
};

// A revolute joint declared in the same mechanical definition supplies the
// reference end (parent frame) and the opposite end (child frame).
template <class Parameters>
struct RevoluteForceElementDefinition {
    std::string name;
    std::string joint_name;
    Parameters parameters{};
    std::size_t force_element_order{};
};

using VehicleTranslationalSpringDamperDefinition =
    ForceElementDefinition<forces::TranslationalSpringDamperParameters>;
using VehicleRollSpringDamperCoupleDefinition =
    ForceElementDefinition<forces::RollSpringDamperCoupleParameters>;
using VehicleSeriesSpringViscousDamperDefinition =
    SingleAxisForceElementDefinition<forces::SeriesSpringViscousDamperParameters>;
using VehiclePointToPointSeriesSpringBilinearDamperDefinition =
    ForceElementDefinition<forces::PointToPointSeriesSpringBilinearDamperParameters>;
using PointToPointLinearSpringDamperDefinition =
    ForceElementDefinition<forces::PointToPointLinearSpringDamperParameters>;
using PointToPointHystereticSpringDefinition =
    ForceElementDefinition<forces::PointToPointHystereticSpringParameters>;
using VehicleSaturatedPiecewiseLinearDamperDefinition =
    SingleAxisForceElementDefinition<forces::SaturatedPiecewiseLinearDamperParameters>;
using VehicleReferenceFrameLinearBushingDefinition =
    ForceElementDefinition<forces::ReferenceFrameLinearBushingParameters>;

using VehicleRevoluteSpringDamperDefinition =
    RevoluteForceElementDefinition<forces::RevoluteSpringDamperParameters>;

using VehicleForceElementDefinitions = forces::ForceElementFamilies<
    ForceElementDefinition, SingleAxisForceElementDefinition, RevoluteForceElementDefinition>;

// Holds two frames together in chosen directions and so closes a chain of
// bodies that the joints leave open. What is held is stated as in
// multibody_constraints::FramePairConstraint: the origins along axes of the
// first frame, and of the rotation of the second frame against the first.
// Unless told otherwise it keeps the origins together like a ball joint.
struct VehicleFramePairConstraintDefinition {
    std::string name;
    std::string first_frame_name;
    std::string second_frame_name;
    std::array<bool, 3> origins_held_along{true, true, true};
    multibody_constraints::HeldRotation held_rotation{
        multibody_constraints::HeldRotation::kNothing};
    std::size_t constraint_order{};
    bool may_be_redundant{};
};

struct VehicleDistanceConstraintDefinition {
    std::string name;
    std::string first_frame_name;
    std::string second_frame_name;
    double distance_meters{1.0};
    std::size_t constraint_order{};
    bool may_be_redundant{};
};

struct VehicleCoordinateCouplingTermDefinition {
    std::string joint_name;
    double coefficient{};

    friend bool operator==(const VehicleCoordinateCouplingTermDefinition&,
                           const VehicleCoordinateCouplingTermDefinition&) = default;
};

// A linear combination of joint positions in radians or metres, in term order.
struct VehicleCoordinateCouplingDefinition {
    std::string name;
    std::vector<VehicleCoordinateCouplingTermDefinition> terms;
    double constant{};
    std::size_t constraint_order{};
    bool may_be_redundant{};
};

// Free bodies providing the common station of each left/right wheel pair.
//
// Both interfaces use the same initial station. Each interface declares which
// body receives its contact wrench.
struct VehicleMechanicalTrackStationLayoutDefinition {
    std::vector<std::string> wheel_pair_station_reference_body_names;
};

struct VehicleDefinition {
    std::string vehicle_name;
    // Names the mechanical content of this record. Equality is identity: two
    // records carrying the same identifier are taken to be the same mechanical
    // definition. Whether a user who edits a mechanical parameter also updates
    // this identifier is the caller's responsibility. This module computes no
    // content digest, compares no parameter element by element, and never
    // revises the identifier on its own; a claim of automatic numerical
    // identity detection would be false.
    std::string mechanical_definition_identifier;
    VehicleMechanicalTrackStationLayoutDefinition
        mechanical_track_station_layout;
    std::vector<VehicleRigidBodyDefinition> rigid_bodies;
    std::vector<VehicleFixedFrameDefinition> fixed_frames;
    std::vector<VehicleAngleDrivenFrameDefinition> angle_driven_frames{};
    std::vector<VehicleRevoluteJointDefinition> revolute_joints;
    std::vector<VehicleBallRpyJointDefinition> ball_rpy_joints;
    std::vector<VehiclePrismaticJointDefinition> prismatic_joints{};
    std::vector<VehicleWeldJointDefinition> weld_joints;
    VehicleForceElementDefinitions force_elements{};
    std::vector<forces::ActiveTorqueCoupleDefinition> active_torque_couples{};
    std::vector<forces::TyreRoadContactDefinition> tyre_road_contacts{};
    // All kinds share the order of the constraints array in the file.
    std::vector<VehicleFramePairConstraintDefinition> frame_pair_constraints{};
    std::vector<VehicleDistanceConstraintDefinition> distance_constraints{};
    std::vector<VehicleCoordinateCouplingDefinition> coordinate_couplings{};

    [[nodiscard]] bool HasConstraints() const {
        return !frame_pair_constraints.empty() || !distance_constraints.empty() ||
               !coordinate_couplings.empty();
    }
};

namespace internal {

inline constexpr auto kConstraintDeclarations = [](const VehicleDefinition& vehicle, auto take) {
    for (const auto& pair : vehicle.frame_pair_constraints) take(pair, pair.constraint_order);
    for (const auto& link : vehicle.distance_constraints) take(link, link.constraint_order);
    for (const auto& coupling : vehicle.coordinate_couplings)
        take(coupling, coupling.constraint_order);
};

inline constexpr auto kForceElementDeclarations = [](const VehicleDefinition& vehicle, auto take) {
    const auto collect = [&](const auto& elements) {
        for (const auto& element : elements) take(element, element.force_element_order);
    };
    forces::VisitForceElementFamilies(collect, vehicle.force_elements);
};

// Keep file order across kinds, including after an edit leaves gaps in the numbering.
void VisitInFileOrder(const VehicleDefinition& vehicle, auto declarations, auto& visit) {
    struct Row {
        std::size_t order;
        std::function<void()> visit_record;
    };
    std::vector<Row> rows;
    declarations(vehicle, [&](const auto& record, std::size_t order) {
        rows.push_back({order, [&visit, &record] { visit(record); }});
    });
    std::ranges::stable_sort(rows, {}, &Row::order);
    for (const auto& row : rows) row.visit_record();
}

std::size_t NextDeclarationOrder(const VehicleDefinition& vehicle, auto declarations) {
    std::size_t next{};
    declarations(vehicle, [&](const auto&, std::size_t order) {
        next = std::max(next, order + 1);
    });
    return next;
}

}  // namespace internal

template <typename Visitor>
void VisitConstraintsInOrder(const VehicleDefinition& vehicle, Visitor&& visit) {
    internal::VisitInFileOrder(vehicle, internal::kConstraintDeclarations, visit);
}

[[nodiscard]] inline std::size_t NextConstraintOrder(const VehicleDefinition& vehicle) {
    return internal::NextDeclarationOrder(vehicle, internal::kConstraintDeclarations);
}

template <typename Visitor>
void VisitForceElementsInOrder(const VehicleDefinition& vehicle, Visitor&& visit) {
    internal::VisitInFileOrder(vehicle, internal::kForceElementDeclarations, visit);
}

[[nodiscard]] inline std::size_t NextForceElementOrder(const VehicleDefinition& vehicle) {
    return internal::NextDeclarationOrder(vehicle, internal::kForceElementDeclarations);
}

enum class FrameUse {
    kMarkerOwner,
    kJointParent,
    kJointChild,
    kForceEnd,
    kConstraintEnd,
    kBodyOrigin
};

constexpr bool AllowsDescendantFrames(FrameUse use) {
    return use == FrameUse::kForceEnd || use == FrameUse::kConstraintEnd;
}

// A null body denotes the world. A marker and its owner share a body, but
// only an origin can itself own a marker.
struct FrameDeclaration {
    const VehicleRigidBodyDefinition* body;
    bool is_origin;
    [[nodiscard]] bool Allows(FrameUse use) const;
};

[[nodiscard]] std::string FrameReferenceError(FrameUse use, const std::string& name);
[[nodiscard]] std::optional<FrameDeclaration> ResolveFrameDeclaration(
    const VehicleDefinition& model, std::string_view name);
[[nodiscard]] std::optional<std::string_view> FrameNameError(std::string_view name);

}  // namespace orvd::configuration
