#include "vehicle_definition_validation.h"

#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "configuration_identifier_validation.h"
#include "point_to_point_spring_definition_validation.h"
#include "record_validation_error.h"
#include "vehicle_definition_inertia.h"
#include "vehicle_definition_invariants.h"

namespace orvd::configuration {

std::optional<std::string_view> FrameNameError(std::string_view name) {
    if (IsWorldFrameName(name))
        return "'world' is the name of the world's own body and frame, which no other body or "
               "frame can take";
    return {};
}

bool FrameDeclaration::Allows(FrameUse use) const {
    switch (use) {
        case FrameUse::kMarkerOwner: return is_origin;
        case FrameUse::kJointParent:
        case FrameUse::kForceEnd:
        case FrameUse::kConstraintEnd: return true;
        case FrameUse::kJointChild: return body != nullptr;
        case FrameUse::kBodyOrigin: return body != nullptr && is_origin;
    }
    std::unreachable();
}

std::string FrameReferenceError(FrameUse use, const std::string& name) {
    const std::string message = "cannot reference '" + name + "'. Use ";
    switch (use) {
        case FrameUse::kMarkerOwner: return message + "the world origin or a rigid body at this level.";
        case FrameUse::kJointParent: return message + "the world origin or a frame at this level.";
        case FrameUse::kJointChild: return message + "a frame on a rigid body at this level.";
        case FrameUse::kForceEnd:
        case FrameUse::kConstraintEnd:
            return message + "the world origin or a frame declared at this level or below.";
        case FrameUse::kBodyOrigin: return message + "a rigid body at this level.";
    }
    std::unreachable();
}

std::optional<FrameDeclaration> ResolveFrameDeclaration(const VehicleDefinition& model,
                                                         std::string_view name) {
    const auto resolve_origin = [&](std::string_view owner) -> std::optional<FrameDeclaration> {
        if (IsWorldFrameName(owner))
            return FrameDeclaration{nullptr, true};
        const auto body = std::ranges::find(model.rigid_bodies, owner,
                                            &VehicleRigidBodyDefinition::name);
        if (body == model.rigid_bodies.end())
            return {};
        return FrameDeclaration{&*body, true};
    };
    if (auto origin = resolve_origin(name))
        return origin;
    const auto on_owner = [&](const std::string& name_of_owner) -> std::optional<FrameDeclaration> {
        if (auto origin = resolve_origin(name_of_owner))
            return FrameDeclaration{origin->body, false};
        return {};
    };
    const auto marker = std::ranges::find(model.fixed_frames, name, &VehicleFixedFrameDefinition::name);
    if (marker != model.fixed_frames.end()) return on_owner(marker->body_name);
    const auto driven = std::ranges::find(model.angle_driven_frames, name,
                                          &VehicleAngleDrivenFrameDefinition::name);
    if (driven != model.angle_driven_frames.end()) return on_owner(driven->parent_frame_name);
    return {};
}

}  // namespace orvd::configuration

namespace orvd::configuration::internal {
namespace {

std::string ElementPath(const std::string& path, std::size_t index) {
    return path + "[" + std::to_string(index) + "]";
}

const std::string& DeclarationName(const auto& record) { return record.name; }
const std::string& DeclarationName(const forces::ActiveTorqueCoupleDefinition& record) {
    return record.channel_name;
}

void RequireFrame(const VehicleDefinition& model, FrameUse use, const std::string& name,
                  const auto& record, const std::string& path, const char* field) {
    const auto frame = ResolveFrameDeclaration(model, name);
    if (frame && !frame->Allows(use))
        throw RecordValidationError(typeid(record), DeclarationName(record),
                                    path + "." + field + " " + FrameReferenceError(use, name), field);
    if (!frame) {
        throw RecordValidationError(
            typeid(record), DeclarationName(record),
            path + "." + field + " names '" + name + "', which this description never declares",
            field);
    }
}

void RequireAxis(const std::string& axis, const std::string& path) {
    if (axis != "longitudinal" && axis != "lateral" && axis != "vertical") {
        throw std::invalid_argument(path + " must be 'longitudinal', 'lateral' or 'vertical'");
    }
}

void RequirePositive(double value, const std::string& path) {
    if (!(value > 0.0)) {
        throw std::invalid_argument(path + " must be a strictly positive number");
    }
}

void RequireNonNegative(const Eigen::Vector3d& values, const std::string& path) {
    if ((values.array() < 0.0).any()) {
        throw std::invalid_argument(path + " must be three finite non-negative coefficients");
    }
}

}  // namespace

void RequireActiveTorqueBodyReferences(const VehicleDefinition& vehicle,
                                      const forces::ActiveTorqueCoupleDefinition& couple,
                                      const std::string& path) {
    const auto at = path + ".active_torque_couples['" + couple.channel_name + "']";
    RequireFrame(vehicle, FrameUse::kBodyOrigin, couple.axis_provider_body_name, couple, at,
                 "axis_provider_body_name");
    RequireFrame(vehicle, FrameUse::kBodyOrigin, couple.driven_body_name, couple, at,
                 "driven_body_name");
    RequireFrame(vehicle, FrameUse::kBodyOrigin, couple.reaction_body_name, couple, at,
                 "reaction_body_name");
}

void RequireTyreBodyReference(const VehicleDefinition& vehicle,
                              const forces::TyreRoadContactDefinition& tyre,
                              const std::string& path) {
    RequireFrame(vehicle, FrameUse::kBodyOrigin, tyre.wheel_body_name, tyre,
                 path + ".tyre_road_contacts['" + tyre.name + "']", "wheel_body_name");
}

bool HasSingleCoordinateJoint(const VehicleDefinition& vehicle, const std::string& name) {
    return std::ranges::contains(vehicle.revolute_joints, name,
                                 &VehicleRevoluteJointDefinition::name) ||
           std::ranges::contains(vehicle.prismatic_joints, name,
                                 &VehiclePrismaticJointDefinition::name);
}

std::optional<CouplingTermsError> CheckCouplingTerms(
    std::span<const VehicleCoordinateCouplingTermDefinition> terms,
    const std::function<bool(const std::string&)>& names_single_coordinate_joint) {
    std::unordered_set<std::string> joints;
    bool nonzero = false;
    for (std::size_t i = 0; i < terms.size(); ++i) {
        const auto& term = terms[i];
        if (!names_single_coordinate_joint(term.joint_name))
            return CouplingTermsError{i, "joint_name", "'" + term.joint_name +
                                          "' must name a revolute or prismatic joint"};
        if (!joints.insert(term.joint_name).second)
            return CouplingTermsError{i, "joint_name", "repeats joint '" + term.joint_name + "'"};
        if (!std::isfinite(term.coefficient))
            return CouplingTermsError{i, "coefficient", "must be finite"};
        if (term.coefficient != 0.0) nonzero = true;
    }
    if (!nonzero)
        return CouplingTermsError{{}, {}, "must include at least one nonzero coefficient"};
    return {};
}

void RequireCoordinateCoupling(
    const VehicleCoordinateCouplingDefinition& coupling, const std::string& path,
    const std::function<bool(const std::string&)>& names_single_coordinate_joint) {
    if (!std::isfinite(coupling.constant))
        throw RecordValidationError(typeid(coupling), coupling.name,
                                    path + ".constant must be finite", "constant");
    if (auto error = CheckCouplingTerms(coupling.terms, names_single_coordinate_joint)) {
        auto location = path + ".terms";
        if (error->index)
            location += "[" + std::to_string(*error->index) + "]." + std::string(error->member);
        throw RecordValidationError(typeid(coupling), coupling.name,
                                    location + " " + error->reason, "terms");
    }
}

void RequireVehicleDefinitionDeclarationInvariants(const VehicleDefinition& vehicle,
                                                   const std::string& path) {
    if (vehicle.vehicle_name.empty()) {
        throw std::invalid_argument(path + ".vehicle_name must be a non-empty string");
    }
    RequireConfigurationIdentifier(vehicle.mechanical_definition_identifier,
                                   path + ".mechanical_definition_identifier",
                                   "mechanical definition identifier");

    RequireVehicleMechanicalTrackStationLayoutInvariants(vehicle, path);

    for (std::size_t index = 0; index < vehicle.fixed_frames.size(); ++index) {
        const auto& frame = vehicle.fixed_frames[index];
        RequireFrame(vehicle, FrameUse::kMarkerOwner, frame.body_name, frame,
                     ElementPath(path + ".fixed_frames", index), "body_name");
    }
    for (std::size_t index = 0; index < vehicle.angle_driven_frames.size(); ++index) {
        const auto& frame = vehicle.angle_driven_frames[index];
        RequireFrame(vehicle, FrameUse::kMarkerOwner, frame.parent_frame_name, frame,
                     ElementPath(path + ".angle_driven_frames", index), "parent_frame_name");
    }
    const auto require_joint_ends = [&](const char* key, const auto& joints) {
        for (std::size_t index = 0; index < joints.size(); ++index) {
            const auto& joint = joints[index];
            const std::string joint_path = ElementPath(path + "." + key, index);
            RequireFrame(vehicle, FrameUse::kJointParent, joint.parent_frame_name, joint, joint_path,
                         "parent_frame_name");
            RequireFrame(vehicle, FrameUse::kJointChild, joint.child_frame_name, joint, joint_path,
                         "child_frame_name");
        }
    };
    require_joint_ends("revolute_joints", vehicle.revolute_joints);
    require_joint_ends("ball_rpy_joints", vehicle.ball_rpy_joints);
    require_joint_ends("weld_joints", vehicle.weld_joints);
    require_joint_ends("prismatic_joints", vehicle.prismatic_joints);
    for (const auto& couple : vehicle.active_torque_couples)
        RequireActiveTorqueBodyReferences(vehicle, couple, path);
    for (const auto& tyre : vehicle.tyre_road_contacts)
        RequireTyreBodyReference(vehicle, tyre, path);

    std::unordered_map<std::string, std::string> force_name_paths;
    const auto require_force_declarations = [&](const char* key, const auto& elements) {
        for (std::size_t index = 0; index < elements.size(); ++index) {
            const auto& element = elements[index];
            const std::string element_path = ElementPath(path + "." + key, index);
            const std::string name_path = element_path + ".name";
            if (element.name.empty()) {
                throw RecordValidationError(typeid(element), element.name,
                                            name_path + " must be a non-empty force-element name",
                                            "name");
            }
            const auto [first, inserted] = force_name_paths.emplace(element.name, name_path);
            if (!inserted) {
                throw RecordValidationError(typeid(element), element.name,
                                            name_path + " repeats force-element name '" +
                                                element.name + "', first declared at " +
                                                first->second,
                                            "name");
            }
            RequireFrame(vehicle, FrameUse::kForceEnd, element.reference_frame_name, element,
                         element_path, "reference_frame_name");
            RequireFrame(vehicle, FrameUse::kForceEnd, element.opposite_frame_name, element,
                         element_path, "opposite_frame_name");
        }
    };
    require_force_declarations("translational_spring_dampers",
                               vehicle.force_elements.translational_spring_dampers);
    require_force_declarations("roll_spring_damper_couples",
                               vehicle.force_elements.roll_spring_damper_couples);
    require_force_declarations("series_spring_viscous_dampers",
                               vehicle.force_elements.series_spring_viscous_dampers);
    require_force_declarations(
        "point_to_point_series_spring_bilinear_dampers",
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers);
    require_force_declarations("saturated_piecewise_linear_dampers",
                               vehicle.force_elements.saturated_piecewise_linear_dampers);
    require_force_declarations("reference_frame_linear_bushings",
                               vehicle.force_elements.reference_frame_linear_bushings);
    require_force_declarations("point_to_point_linear_spring_dampers",
                               vehicle.force_elements.point_to_point_linear_spring_dampers);
    require_force_declarations("point_to_point_hysteretic_springs",
                               vehicle.force_elements.point_to_point_hysteretic_springs);

    if (!vehicle.HasConstraints()) return;
    // A constraint is told from the joints by name wherever their forces are listed together.
    std::unordered_set<std::string> joint_and_constraint_names;
    const auto take_joint_names = [&](const auto& joints) {
        for (const auto& joint : joints) joint_and_constraint_names.insert(joint.name);
    };
    take_joint_names(vehicle.revolute_joints);
    take_joint_names(vehicle.ball_rpy_joints);
    take_joint_names(vehicle.weld_joints);
    take_joint_names(vehicle.prismatic_joints);
    std::size_t index = 0;
    VisitConstraintsInOrder(vehicle, [&]<class Record>(const Record& constraint) {
        const std::string constraint_path = ElementPath(path + ".constraints", index++);
        const auto refuse = [&](const std::string& reason, const char* field) {
            throw RecordValidationError(typeid(constraint), constraint.name,
                                        constraint_path + "." + field + " " + reason, field);
        };
        if (constraint.name.empty()) refuse("must be a non-empty constraint name", "name");
        if (!joint_and_constraint_names.insert(constraint.name).second)
            refuse("repeats '" + constraint.name + "', the name of a joint or another constraint",
                   "name");
        if constexpr (std::same_as<Record, VehicleCoordinateCouplingDefinition>) {
            RequireCoordinateCoupling(constraint, constraint_path, [&](const std::string& name) {
                return HasSingleCoordinateJoint(vehicle, name);
            });
        } else {
            RequireFrame(vehicle, FrameUse::kConstraintEnd, constraint.first_frame_name, constraint,
                         constraint_path, "first_frame_name");
            RequireFrame(vehicle, FrameUse::kConstraintEnd, constraint.second_frame_name,
                         constraint, constraint_path, "second_frame_name");
            if (constraint.first_frame_name == constraint.second_frame_name)
                refuse("names the first frame again", "second_frame_name");
            if constexpr (std::same_as<Record, VehicleDistanceConstraintDefinition>) {
                const double length = constraint.distance_meters;
                if (!(std::isfinite(length) && length > 0.0))
                    refuse("must be a finite positive distance", "distance_meters");
            } else if (constraint.origins_held_along == std::array<bool, 3>{} &&
                       constraint.held_rotation == multibody_constraints::HeldRotation::kNothing) {
                refuse("leaves the origins free while no rotation is held: the constraint holds "
                       "nothing", "origins_held_along");
            }
        }
    });
}

void RequireVehicleDefinitionInvariants(const VehicleDefinition& vehicle, const std::string& path) {
    for (std::size_t index = 0; index < vehicle.rigid_bodies.size(); ++index) {
        const auto& body = vehicle.rigid_bodies[index];
        const std::string body_path = ElementPath(path + ".rigid_bodies", index);
        try {
            RequireValidRigidBodyInertia(body);
        } catch (const RecordValidationError<>& error) {
            throw std::invalid_argument(body_path + "." + error.field_name + ": " + error.what());
        }
    }
    for (std::size_t index = 0; index < vehicle.fixed_frames.size(); ++index) {
        const auto& rotation = vehicle.fixed_frames[index].rotation_in_body_frame;
        constexpr double kRotationTolerance = 1.0e-12;
        const Eigen::Matrix3d gram = rotation.transpose() * rotation;
        if ((gram - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > kRotationTolerance ||
            std::abs(rotation.determinant() - 1.0) > kRotationTolerance) {
            throw std::invalid_argument(ElementPath(path + ".fixed_frames", index) +
                                        ".rotation_in_body_frame must be a finite right-handed "
                                        "orthonormal rotation matrix");
        }
    }
    for (std::size_t index = 0; index < vehicle.force_elements.series_spring_viscous_dampers.size();
         ++index) {
        RequireAxis(vehicle.force_elements.series_spring_viscous_dampers[index].axis,
                    ElementPath(path + ".series_spring_viscous_dampers", index) + ".axis");
    }
    for (std::size_t index = 0;
         index < vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.size();
         ++index) {
        const auto& element =
            vehicle.force_elements.point_to_point_series_spring_bilinear_dampers[index];
        const std::string element_path =
            ElementPath(path + ".point_to_point_series_spring_bilinear_dampers", index);
        RequirePositive(element.series_stiffness_newtons_per_meter,
                        element_path + ".series_stiffness_newtons_per_meter");
        RequirePositive(element.damping_below_knee_newton_seconds_per_meter,
                        element_path + ".damping_below_knee_newton_seconds_per_meter");
        RequirePositive(element.knee_force_newtons, element_path + ".knee_force_newtons");
        RequirePositive(element.damping_above_knee_newton_seconds_per_meter,
                        element_path + ".damping_above_knee_newton_seconds_per_meter");
    }
    for (std::size_t index = 0;
         index < vehicle.force_elements.saturated_piecewise_linear_dampers.size(); ++index) {
        RequireAxis(vehicle.force_elements.saturated_piecewise_linear_dampers[index].axis,
                    ElementPath(path + ".saturated_piecewise_linear_dampers", index) + ".axis");
    }
    for (std::size_t index = 0;
         index < vehicle.force_elements.reference_frame_linear_bushings.size(); ++index) {
        const auto& element = vehicle.force_elements.reference_frame_linear_bushings[index];
        const std::string element_path =
            ElementPath(path + ".reference_frame_linear_bushings", index);
        RequireNonNegative(element.translational_stiffness_newtons_per_meter,
                           element_path + ".translational_stiffness_newtons_per_meter");
        RequireNonNegative(element.translational_damping_newton_seconds_per_meter,
                           element_path + ".translational_damping_newton_seconds_per_meter");
        RequireNonNegative(element.rotational_damping_newton_meter_seconds_per_radian,
                           element_path + ".rotational_damping_newton_meter_seconds_per_radian");
    }
    for (std::size_t index = 0;
         index < vehicle.force_elements.point_to_point_linear_spring_dampers.size(); ++index) {
        RequirePointToPointLinearSpringDamperInvariants(
            vehicle.force_elements.point_to_point_linear_spring_dampers[index],
            ElementPath(path + ".point_to_point_linear_spring_dampers", index));
    }
    for (std::size_t index = 0;
         index < vehicle.force_elements.point_to_point_hysteretic_springs.size(); ++index) {
        RequirePointToPointHystereticSpringInvariants(
            vehicle.force_elements.point_to_point_hysteretic_springs[index],
            ElementPath(path + ".point_to_point_hysteretic_springs", index));
    }
    RequireVehicleDefinitionDeclarationInvariants(vehicle, path);
}

}  // namespace orvd::configuration::internal
