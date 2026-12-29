#include "orvd/configuration/assemble_vehicle_multibody_model.h"

#include <algorithm>
#include <functional>
#include <iterator>
#include <span>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "orvd/multibody_runtime/multibody_physical_parameters.h"
#include "orvd/track_geometry/track_inertial_frame.h"
#include "record_validation_error.h"
#include "vehicle_definition_inertia.h"
#include "vehicle_instance_assembly.h"

namespace orvd::configuration {
namespace {

using multibody_model::FrameHandle;
using multibody_model::MultibodyModel;
using multibody_model::RigidBodyHandle;

// The unit inertia about the body origin that the multibody layer wants, from
// the inertia about the centre of mass that the record states.
//
//   I_Bo = I_Bcm + m * (|c|^2 * 1 - c * c^T),   G_Bo = I_Bo / m
//
// with c the offset of the centre of mass from the body origin. The shift term
// is even in c, so inverting this map cannot reveal a sign error in the offset:
// the mass matrix coupling block, which is odd in c, is what shows whether this
// conversion carried the sign through. Neither can say whether the record's own
// sign is the one the source model states — that comparison is against the
// source, not against anything the record and the model can check between them.
multibody_runtime::RigidBodyInertiaParameters UnitInertiaAboutBodyOrigin(
    const VehicleRigidBodyDefinition& body) {
    const Eigen::Vector3d& c = body.center_of_mass_in_body_frame_meters;
    const Eigen::Vector3d& moments =
        body.inertia_moments_about_center_of_mass_kilogram_square_meters;
    const Eigen::Vector3d& products =
        body.inertia_products_about_center_of_mass_kilogram_square_meters;

    Eigen::Matrix3d inertia_about_center_of_mass;
    inertia_about_center_of_mass << moments.x(), products.x(), products.y(),
        products.x(), moments.y(), products.z(),
        products.y(), products.z(), moments.z();

    const Eigen::Matrix3d shift =
        c.squaredNorm() * Eigen::Matrix3d::Identity() - c * c.transpose();
    const Eigen::Matrix3d unit_inertia_about_body_origin =
        inertia_about_center_of_mass / body.mass_kilograms + shift;

    multibody_runtime::RigidBodyInertiaParameters parameters;
    parameters.mass_kilograms = body.mass_kilograms;
    parameters.center_of_mass_in_body_frame = c;
    parameters.unit_inertia_moments =
        unit_inertia_about_body_origin.diagonal();
    parameters.unit_inertia_products =
        Eigen::Vector3d(unit_inertia_about_body_origin(0, 1),
                        unit_inertia_about_body_origin(0, 2),
                        unit_inertia_about_body_origin(1, 2));
    return parameters;
}

forces::ForceElementAxis ParseAxis(const auto& element, const std::string& what) {
    const auto& axis = element.axis;
    if (axis == "longitudinal") {
        return forces::ForceElementAxis::kLongitudinal;
    }
    if (axis == "lateral") {
        return forces::ForceElementAxis::kLateral;
    }
    if (axis == "vertical") {
        return forces::ForceElementAxis::kVertical;
    }
    throw internal::RecordValidationError(
        typeid(element), element.name,
        what + " states an axis '" + axis + "' this library does not know");
}

// Where a force element's end attaches, resolved once by name.  The finalized
// model remains authoritative for the frame's carrier body and body-fixed
// origin; an edited source record cannot tear those apart afterwards.
struct EndResolver {
    const MultibodyModel* model;

    forces::ForceElementEnd operator()(const auto& element, const std::string& frame_name,
                                       const std::string& what) const {
        try {
            return forces::ForceElementEnd{model->GetFrameByName(frame_name)};
        } catch (const std::invalid_argument&) {
            throw internal::RecordValidationError(typeid(element), element.name,
                                                  what + " names frame '" + frame_name +
                                                      "', which the assembled model does not "
                                                      "contain");
        }
    }
};

void AppendPointToPointLinearSpringDampers(
    std::span<const PointToPointLinearSpringDamperDefinition> definitions,
    const internal::SolverName& qualified, const MultibodyModel& model,
    forces::VehicleForceElementCollection& elements) {
    const EndResolver resolve{&model};
    for (const auto& element : definitions) {
        const auto name = qualified(element.name);
        const std::string what = "point-to-point linear spring-damper '" + name + "'";
        elements.point_to_point_linear_spring_dampers.push_back(
            {name,
             resolve(element, qualified(element.reference_frame_name), what + " reference end"),
             resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
             element.nominal_length_meters, element.stiffness_newtons_per_meter,
             element.damping_newton_seconds_per_meter});
    }
}

void AppendPointToPointHystereticSprings(
    std::span<const PointToPointHystereticSpringDefinition> definitions,
    const internal::SolverName& qualified, const MultibodyModel& model,
    forces::VehicleForceElementCollection& elements) {
    const EndResolver resolve{&model};
    for (const auto& element : definitions) {
        const auto name = qualified(element.name);
        const std::string what = "point-to-point hysteretic spring '" + name + "'";
        elements.point_to_point_hysteretic_springs.push_back(
            {name,
             resolve(element, qualified(element.reference_frame_name), what + " reference end"),
             resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
             element.nominal_length_meters, element.stiffness_newtons_per_meter,
             element.hysteresis_ratio, element.hysteresis_transition_speed_meters_per_second});
    }
}

}  // namespace

void internal::AppendVehicleForceElements(const VehicleDefinition& vehicle,
                                          const SolverName& qualified, const MultibodyModel& model,
                                          forces::VehicleForceElementCollection& elements) {
    const EndResolver resolve{&model};

    std::vector<forces::TranslationalSpringDamper> translational;
    translational.reserve(vehicle.force_elements.translational_spring_dampers.size());
    for (const auto& element : vehicle.force_elements.translational_spring_dampers) {
        const std::string what = "translational spring-damper '" + element.name + "'";
        translational.push_back(forces::TranslationalSpringDamper{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            element.stiffness_newtons_per_meter, element.damping_newton_seconds_per_meter});
    }

    std::vector<forces::RollSpringDamperCouple> roll;
    roll.reserve(vehicle.force_elements.roll_spring_damper_couples.size());
    for (const auto& element : vehicle.force_elements.roll_spring_damper_couples) {
        const std::string what = "roll spring-damper couple '" + element.name + "'";
        roll.push_back(forces::RollSpringDamperCouple{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            element.stiffness_newton_meters_per_radian,
            element.damping_newton_meter_seconds_per_radian});
    }

    std::vector<forces::SeriesSpringViscousDamper> series;
    series.reserve(vehicle.force_elements.series_spring_viscous_dampers.size());
    for (const auto& element : vehicle.force_elements.series_spring_viscous_dampers) {
        const std::string what = "series spring-viscous damper '" + element.name + "'";
        series.push_back(forces::SeriesSpringViscousDamper{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            ParseAxis(element, what), element.series_stiffness_newtons_per_meter,
            element.series_damping_newton_seconds_per_meter});
    }

    std::vector<forces::PointToPointSeriesSpringBilinearDamper> point_to_point;
    point_to_point.reserve(
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.size());
    for (const auto& element :
         vehicle.force_elements.point_to_point_series_spring_bilinear_dampers) {
        const std::string what =
            "point-to-point series spring-bilinear damper '" + element.name + "'";
        point_to_point.push_back(forces::PointToPointSeriesSpringBilinearDamper{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            element.series_stiffness_newtons_per_meter,
            element.damping_below_knee_newton_seconds_per_meter, element.knee_force_newtons,
            element.damping_above_knee_newton_seconds_per_meter});
    }

    std::vector<forces::SaturatedPiecewiseLinearDamper> clipped;
    clipped.reserve(vehicle.force_elements.saturated_piecewise_linear_dampers.size());
    for (const auto& element : vehicle.force_elements.saturated_piecewise_linear_dampers) {
        const std::string what =
            "saturated piecewise linear damper '" + element.name + "'";
        std::vector<forces::SaturatedPiecewiseLinearDamperPoint> curve;
        curve.reserve(element.curve.size());
        for (const auto& point : element.curve) {
            curve.push_back(forces::SaturatedPiecewiseLinearDamperPoint{
                point.relative_velocity_meters_per_second, point.force_newtons});
        }
        clipped.push_back(forces::SaturatedPiecewiseLinearDamper{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            ParseAxis(element, what), std::move(curve)});
    }

    std::vector<forces::ReferenceFrameLinearBushing> bushings;
    bushings.reserve(vehicle.force_elements.reference_frame_linear_bushings.size());
    for (const auto& element : vehicle.force_elements.reference_frame_linear_bushings) {
        const std::string what = "reference-frame linear bushing '" +
                                 element.name + "'";
        bushings.push_back(forces::ReferenceFrameLinearBushing{
            qualified(element.name),
            resolve(element, qualified(element.reference_frame_name), what + " reference end"),
            resolve(element, qualified(element.opposite_frame_name), what + " opposite end"),
            element.translational_stiffness_newtons_per_meter,
            element.translational_damping_newton_seconds_per_meter,
            element.rotational_damping_newton_meter_seconds_per_radian});
    }

    const auto append = [](auto& into, auto& from) {
        into.insert(into.end(), std::make_move_iterator(from.begin()),
                    std::make_move_iterator(from.end()));
    };
    append(elements.translational_spring_dampers, translational);
    append(elements.roll_spring_damper_couples, roll);
    append(elements.series_spring_viscous_dampers, series);
    append(elements.point_to_point_series_spring_bilinear_dampers, point_to_point);
    append(elements.saturated_piecewise_linear_dampers, clipped);
    append(elements.reference_frame_linear_bushings, bushings);
    AppendPointToPointLinearSpringDampers(
        vehicle.force_elements.point_to_point_linear_spring_dampers, qualified, model, elements);
    AppendPointToPointHystereticSprings(vehicle.force_elements.point_to_point_hysteretic_springs,
                                       qualified, model, elements);
}

std::unique_ptr<forces::VehicleForcePlan> BuildVehicleForcePlan(const VehicleDefinition& vehicle,
                                                                const MultibodyModel& model) {
    forces::VehicleForceElementCollection elements;
    internal::AppendVehicleForceElements(vehicle, std::identity{}, model, elements);
    return std::make_unique<forces::VehicleForcePlan>(model, std::move(elements));
}

IntegrationStateFamilies DescribeIntegrationStates(const VehicleDefinition& vehicle) {
    using enum multibody_model::MechanicalCoordinateKind;
    IntegrationStateFamilies states;
    const auto free_bodies = std::ranges::count(vehicle.rigid_bodies, true,
                                                &VehicleRigidBodyDefinition::moves_freely_in_world);
    states.AddCoordinateBlocks(kFreeQuaternion, free_bodies);
    states.AddCoordinateBlocks(kFreeTranslation, free_bodies);
    states.AddCoordinateBlocks(kRevolute, vehicle.revolute_joints.size());
    states.AddCoordinateBlocks(kBallRpy, vehicle.ball_rpy_joints.size());
    states.AddCoordinateBlocks(kPrismatic, vehicle.prismatic_joints.size());
    states.series_force =
        vehicle.force_elements.series_spring_viscous_dampers.size() +
        vehicle.force_elements.point_to_point_series_spring_bilinear_dampers.size();
    states.tyre_lateral_force = vehicle.tyre_road_contacts.size();
    return states;
}

void internal::AppendVehicleMultibodyModel(const VehicleDefinition& vehicle,
                                           const SolverName& qualified, MultibodyModel& model) {
    if (vehicle.vehicle_name.empty()) {
        throw std::invalid_argument(
            "a vehicle description must have a non-empty vehicle name");
    }

    // One name resolves to one frame whether it belongs to a body or to a frame
    // fixed on one: the multibody layer keeps bodies and frames in a single
    // namespace, so the two can never collide.
    // Name lookups on the model itself only answer after finalization, and by
    // then every element is already added, so the assembler keeps its own map
    // of the handles it just created.
    std::unordered_map<std::string, multibody_model::FixedFrameOwner> owners{
        {kWorldFrameName, multibody_model::WorldFrameOwner{}}};
    std::unordered_map<std::string, FrameHandle> frames{{kWorldFrameName, model.world_frame()}};
    for (const VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
        RequireValidRigidBodyInertia(body);
        const RigidBodyHandle handle = WithRecordLocation(typeid(body), body.name, [&] {
            return model.AddRigidBody(qualified(body.name), UnitInertiaAboutBodyOrigin(body));
        });
        owners.emplace(body.name, handle);
        frames.emplace(body.name, model.body_frame(handle));
    }

    for (const VehicleFixedFrameDefinition& frame : vehicle.fixed_frames) {
        multibody_runtime::FixedFramePoseParameters pose;
        pose.R_PF = frame.rotation_in_body_frame;
        pose.p_PoFo_P = frame.position_in_body_frame_meters;
        const auto carrier = owners.find(frame.body_name);
        if (carrier == owners.end()) {
            throw RecordValidationError(typeid(frame), frame.name,
                                        "fixed frame '" + frame.name + "' names body '" +
                                            frame.body_name +
                                            "', which the vehicle description does not declare", "body_name");
        }
        const FrameHandle handle = WithRecordLocation(typeid(frame), frame.name, [&] {
            return model.AddFixedFrame(qualified(frame.name), carrier->second, pose);
        });
        frames.emplace(frame.name, handle);
    }

    const auto frame_handle = [&](const auto& record, const std::string& name, FrameUse use,
                                  const char* field) {
        const auto frame = ResolveFrameDeclaration(vehicle, name);
        if (!frame || !frame->Allows(use))
            throw RecordValidationError(typeid(record), record.name,
                                        "'" + record.name + "' " + field + " " +
                                            FrameReferenceError(use, name), field);
        return frames.at(name);
    };
    for (const auto& frame : vehicle.angle_driven_frames) {
        const auto parent = frame_handle(frame, frame.parent_frame_name,
                                         FrameUse::kMarkerOwner, "parent_frame_name");
        const auto handle = WithRecordLocation(typeid(frame), frame.name, [&] {
            return model.AddAngleDrivenFrame(
                qualified(frame.name), parent,
                {frame.zero_rotation_in_parent_frame, frame.zero_position_in_parent_frame_meters},
                frame.axis_in_parent_frame, qualified(frame.angle_channel_name));
        });
        frames.emplace(frame.name, handle);
    }

    const auto add_joint = [&](const auto& joint, auto add) {
        const auto parent = frame_handle(joint, joint.parent_frame_name, FrameUse::kJointParent,
                                         "parent_frame_name");
        const auto child = frame_handle(joint, joint.child_frame_name, FrameUse::kJointChild,
                                        "child_frame_name");
        WithRecordLocation(typeid(joint), joint.name, [&] { add(qualified(joint.name), parent, child); });
    };
    for (const auto& joint : vehicle.weld_joints)
        add_joint(joint, [&](const auto& name, FrameHandle parent, FrameHandle child) {
            model.AddWeldJoint(name, parent, child);
        });
    for (const auto& joint : vehicle.revolute_joints)
        add_joint(joint, [&](const auto& name, FrameHandle parent, FrameHandle child) {
            model.AddRevoluteJoint(name, parent, child, joint.axis_in_parent_frame,
                                   joint.damping_newton_metre_seconds_per_radian);
        });
    for (const auto& joint : vehicle.ball_rpy_joints)
        add_joint(joint, [&](const auto& name, FrameHandle parent, FrameHandle child) {
            model.AddBallRpyJoint(name, parent, child, joint.default_roll_pitch_yaw_angles_radians);
        });
    for (const auto& joint : vehicle.prismatic_joints)
        add_joint(joint, [&](const auto& name, FrameHandle parent, FrameHandle child) {
            model.AddPrismaticJoint(name, parent, child, joint.axis_in_parent_frame,
                                    joint.damping_newton_seconds_per_meter);
        });

    // Last, so that a description whose joints are wrong fails on the joint
    // rather than on a free-body declaration that would merely be the first
    // statement to notice the tree already closed.
    for (const VehicleRigidBodyDefinition& body : vehicle.rigid_bodies) {
        if (body.moves_freely_in_world) {
            WithRecordLocation(typeid(body), body.name, [&] {
                model.DeclareFreeBody(std::get<RigidBodyHandle>(owners.at(body.name)));
            }, "initial_state.free_bodies");
        }
    }
}

std::unique_ptr<MultibodyModel> AssembleVehicleMultibodyModel(
    const VehicleDefinition& vehicle,
    double gravitational_acceleration_magnitude_meters_per_second_squared) {
    auto model = std::make_unique<MultibodyModel>();
    model->SetGravityVector(track_geometry::GravitationalAccelerationInInertial(
        gravitational_acceleration_magnitude_meters_per_second_squared));
    internal::AppendVehicleMultibodyModel(vehicle, std::identity{}, *model);
    model->Finalize();
    return model;
}

}  // namespace orvd::configuration
