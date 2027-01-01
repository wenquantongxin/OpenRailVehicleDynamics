#include "orvd/forces/vehicle_force_plan.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>

#include "orvd/multibody_model/multibody_frame_spatial_velocity.h"
#include "orvd/multibody_model/multibody_rigid_pose.h"

namespace orvd::forces {
namespace {

using multibody_model::AppliedBodyWrench;
using multibody_model::FrameHandle;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("vehicle force plan: " + detail);
}

int AxisIndex(ForceElementAxis axis) {
    switch (axis) {
        case ForceElementAxis::kLongitudinal:
            return 0;
        case ForceElementAxis::kLateral:
            return 1;
        case ForceElementAxis::kVertical:
            return 2;
    }
    Reject("an element states an axis this library does not know");
}

// The relative motion every family reads: where the opposite frame's origin sits
// relative to the reference frame's origin, how the opposite frame is turned
// relative to it, and how fast both are changing — all expressed in the
// reference frame, because that is the frame the constitutive constants are
// stated in.
struct RelativeMotion {
    Eigen::Vector3d displacement_in_reference_frame_meters;
    Eigen::Matrix3d rotation_of_opposite_in_reference;
    Eigen::Vector3d velocity_in_reference_frame_meters_per_second;
    Eigen::Vector3d angular_velocity_in_reference_frame_radians_per_second;
    // The same displacement in the world, needed for the additional moment, which
    // is a statement about where the two application points are.
    Eigen::Vector3d displacement_in_world_meters;
    Eigen::Matrix3d rotation_of_reference_in_world;
};

RelativeMotion CalcRelativeMotion(const MultibodyModel& model,
                                  const MultibodyEvaluationContext& context,
                                  const ForceElementEnd& reference,
                                  const ForceElementEnd& opposite) {
    const auto reference_pose =
        model.CalcPoseInWorld(context, reference.frame);
    const auto opposite_pose = model.CalcPoseInWorld(context, opposite.frame);
    const auto relative_velocity =
        model.CalcFrameSpatialVelocityRelativeToFrameExpressedInFrame(
            context, opposite.frame, reference.frame, reference.frame);

    RelativeMotion motion;
    motion.rotation_of_reference_in_world = reference_pose.rotation();
    motion.displacement_in_world_meters =
        opposite_pose.translation() - reference_pose.translation();
    motion.displacement_in_reference_frame_meters =
        reference_pose.rotation().transpose() *
        motion.displacement_in_world_meters;
    motion.rotation_of_opposite_in_reference =
        reference_pose.rotation().transpose() * opposite_pose.rotation();
    motion.velocity_in_reference_frame_meters_per_second =
        relative_velocity.translational_velocity_at_frame_origin_meters_per_second();
    motion.angular_velocity_in_reference_frame_radians_per_second =
        relative_velocity.angular_velocity_radians_per_second();
    return motion;
}

int CountBodyEnds(const MultibodyModel& model, const MultibodyEvaluationContext& context,
                  const ForceElementEnd& reference, const ForceElementEnd& opposite) {
    const auto reference_point =
        model.CalcFrameOriginAsBodyFixedPoint(context, reference.frame);
    const auto opposite_point =
        model.CalcFrameOriginAsBodyFixedPoint(context, opposite.frame);
    return reference_point.has_value() + opposite_point.has_value();
}

void RequireFinite(const Eigen::Vector3d& value, const std::string& what) {
    if (!value.allFinite()) {
        Reject(what + " is not finite");
    }
}

void RequirePassive(const Eigen::Vector3d& value, const std::string& what) {
    RequireFinite(value, what);
    if ((value.array() < 0.0).any()) {
        Reject(what + " has a negative component");
    }
}

void RequireUniqueName(const std::string& name, const std::string& what,
                       std::unordered_set<std::string>* names) {
    if (name.empty()) {
        Reject(what + " needs a non-empty name");
    }
    if (!names->insert(name).second) {
        Reject("more than one force element is named '" + name + "'");
    }
}

std::string ElementDescription(std::string_view family, std::size_t index,
                               const std::string& name) {
    if (name.empty()) {
        return std::string(family) + " at index " + std::to_string(index);
    }
    return std::string(family) + " '" + name + "'";
}

void ValidateSaturatedDamperCurve(
    const SaturatedPiecewiseLinearDamper& element, const std::string& what) {
    const auto& curve = element.parameters.curve;
    if (curve.size() < 2) {
        Reject(what + " needs at least two curve points");
    }
    if (curve.front().relative_velocity_meters_per_second != 0.0 ||
        curve.front().force_newtons != 0.0) {
        Reject(what +
               " must start at the origin; the curve states the non-negative "
               "half and the other half is its odd reflection");
    }
    for (std::size_t point = 0; point < curve.size(); ++point) {
        const auto& current = curve[point];
        if (!std::isfinite(current.relative_velocity_meters_per_second) ||
            !std::isfinite(current.force_newtons)) {
            Reject(what + " has a curve point that is not finite");
        }
        if (current.force_newtons < 0.0) {
            Reject(what +
                   " has a negative force on its non-negative velocity half, "
                   "which would create rather than dissipate energy");
        }
        if (point == 0) {
            continue;
        }
        const auto& previous = curve[point - 1];
        if (!(current.relative_velocity_meters_per_second >
              previous.relative_velocity_meters_per_second)) {
            Reject(what +
                   " has curve points that do not ascend strictly in "
                   "velocity");
        }
    }
}

double EvaluateValidatedSaturatedDamperCurve(
    const SaturatedPiecewiseLinearDamper& damper,
    double relative_velocity_meters_per_second) {
    const double sign = relative_velocity_meters_per_second < 0.0 ? -1.0 : 1.0;
    const double speed = std::abs(relative_velocity_meters_per_second);
    const auto& curve = damper.parameters.curve;
    if (speed >= curve.back().relative_velocity_meters_per_second) {
        return sign * curve.back().force_newtons;
    }
    for (std::size_t point = 1; point < curve.size(); ++point) {
        const auto& upper = curve[point];
        if (speed <= upper.relative_velocity_meters_per_second) {
            const auto& lower = curve[point - 1];
            const double span = upper.relative_velocity_meters_per_second -
                                lower.relative_velocity_meters_per_second;
            const double fraction =
                (speed - lower.relative_velocity_meters_per_second) / span;
            return sign * (lower.force_newtons +
                           fraction * (upper.force_newtons -
                                       lower.force_newtons));
        }
    }
    return sign * curve.back().force_newtons;
}

double InverseBilinearDamping(
    const PointToPointSeriesSpringBilinearDamperParameters& parameters, double force) {
    const double magnitude = std::abs(force);
    if (magnitude <= parameters.knee_force_newtons) {
        return force / parameters.damping_below_knee_newton_seconds_per_meter;
    }
    return std::copysign(
        parameters.knee_force_newtons / parameters.damping_below_knee_newton_seconds_per_meter +
            (magnitude - parameters.knee_force_newtons) /
                parameters.damping_above_knee_newton_seconds_per_meter,
        force);
}

double BilinearDamping(const PointToPointSeriesSpringBilinearDamperParameters& parameters,
                       double velocity) {
    const double speed = std::abs(velocity);
    const double knee_speed =
        parameters.knee_force_newtons / parameters.damping_below_knee_newton_seconds_per_meter;
    if (speed <= knee_speed) {
        return parameters.damping_below_knee_newton_seconds_per_meter * velocity;
    }
    return std::copysign(
        parameters.knee_force_newtons +
            parameters.damping_above_knee_newton_seconds_per_meter * (speed - knee_speed),
        velocity);
}

struct PointToPointMotion {
    double length_meters;
    double length_rate_meters_per_second;
};

PointToPointMotion CalcPointToPointMotion(const RelativeMotion& motion, std::string_view name) {
    const double length = motion.displacement_in_world_meters.stableNorm();
    if (!(length > 0.0) || !std::isfinite(length)) {
        throw std::runtime_error("point-to-point element '" + std::string(name) +
                                 "' has zero or non-finite attachment separation");
    }
    const double rate = (motion.displacement_in_reference_frame_meters / length)
                            .dot(motion.velocity_in_reference_frame_meters_per_second);
    return {length, rate};
}

PointToPointLinearSpringDamperObservation EvaluateLinearPointToPoint(
    const PointToPointLinearSpringDamper& element, const RelativeMotion& motion) {
    const auto& parameters = element.parameters;
    const auto [length, rate] = CalcPointToPointMotion(motion, element.name);
    const double spring =
        parameters.stiffness_newtons_per_meter * (length - parameters.nominal_length_meters);
    const double damping = parameters.damping_newton_seconds_per_meter * rate;
    return {length, rate, spring, damping, spring + damping};
}

PointToPointHystereticSpringObservation EvaluateHystereticPointToPoint(
    const PointToPointHystereticSpring& element, double nominal_force,
    const RelativeMotion& motion) {
    const auto& parameters = element.parameters;
    const auto [length, rate] = CalcPointToPointMotion(motion, element.name);
    const double spring =
        parameters.stiffness_newtons_per_meter * (length - parameters.nominal_length_meters) +
        nominal_force;
    const double hysteresis =
        parameters.hysteresis_ratio * std::abs(spring) *
        std::clamp(rate / parameters.hysteresis_transition_speed_meters_per_second, -1.0, 1.0);
    return {length, rate, spring, hysteresis, spring + hysteresis};
}

struct PointPlaneContactLoad {
    double penetration;
    double penetration_rate;
    double slip_speed;
    Eigen::Vector3d force_in_reference;
};

PointPlaneContactLoad EvaluatePointPlaneContact(const PointPlaneContact& element,
                                               const RelativeMotion& motion) {
    const double penetration = motion.displacement_in_reference_frame_meters.z();
    // The force acts at the material point. Evaluate the rotating plane's velocity
    // there as well, since its tangential velocity at the projection can differ.
    const auto& velocity = motion.velocity_in_reference_frame_meters_per_second;
    if (penetration <= 0.0) {
        return {penetration, velocity.z(), 0.0, Eigen::Vector3d::Zero()};
    }
    const auto& parameters = element.parameters;
    const double damping = parameters.normal_damping_newton_seconds_per_meter *
                           std::min(penetration / parameters.damping_transition_depth_meters, 1.0);
    const double normal = std::max(
        0.0, parameters.normal_stiffness_newtons_per_meter * penetration + damping * velocity.z());
    const double slip_speed = velocity.head<2>().norm();
    const double scale =
        std::max(slip_speed, parameters.friction_transition_speed_meters_per_second);
    Eigen::Vector3d force;
    force.head<2>() = parameters.friction_coefficient * normal * (velocity.head<2>() / scale);
    force.z() = normal;
    return {penetration, velocity.z(), slip_speed, force};
}

std::pair<double, double> RevoluteAngleAndSpeed(const MultibodyModel& model,
                                               const MultibodyEvaluationContext& context,
                                               multibody_model::JointHandle joint) {
    return {context.generalized_positions()[model.GetJointPositionRange(joint).start()],
            context.generalized_velocities()[model.GetJointVelocityRange(joint).start()]};
}

void RequireValidParameters(const TranslationalSpringDamper& element, const std::string& what) {
    const auto& parameters = element.parameters;
    RequirePassive(parameters.stiffness_newtons_per_meter, what + " stiffness");
    RequirePassive(parameters.damping_newton_seconds_per_meter, what + " damping");
}

void RequireRotationalStiffnessAndDamping(const auto& parameters, const std::string& what) {
    if (!std::isfinite(parameters.stiffness_newton_meters_per_radian) ||
        parameters.stiffness_newton_meters_per_radian < 0.0 ||
        !std::isfinite(parameters.damping_newton_meter_seconds_per_radian) ||
        parameters.damping_newton_meter_seconds_per_radian < 0.0) {
        Reject(what + " needs finite non-negative stiffness and damping");
    }
}

void RequireValidParameters(const RollSpringDamperCouple& element, const std::string& what) {
    RequireRotationalStiffnessAndDamping(element.parameters, what);
}

void RequireValidParameters(const SeriesSpringViscousDamper& element, const std::string& what) {
    const auto& parameters = element.parameters;
    (void)AxisIndex(element.axis);
    // Either constant at zero leaves the constitutive law without a time
    // constant: the element would be algebraic, and belongs to a different
    // family and to no state component.
    if (!(parameters.series_stiffness_newtons_per_meter > 0.0) ||
        !std::isfinite(parameters.series_stiffness_newtons_per_meter) ||
        !(parameters.series_damping_newton_seconds_per_meter > 0.0) ||
        !std::isfinite(parameters.series_damping_newton_seconds_per_meter)) {
        Reject(what +
               " needs a finite positive series stiffness and damping; with "
               "either at zero it is an algebraic element and carries no "
               "state");
    }
    if (!std::isfinite(parameters.series_stiffness_newtons_per_meter /
                       parameters.series_damping_newton_seconds_per_meter)) {
        Reject(what +
               " has stiffness divided by damping outside the finite "
               "binary64 range");
    }
}

void RequireValidParameters(const PointToPointSeriesSpringBilinearDamper& element,
                            const std::string& what) {
    const auto& parameters = element.parameters;
    const double stiffness = parameters.series_stiffness_newtons_per_meter;
    const double inner_damping = parameters.damping_below_knee_newton_seconds_per_meter;
    const double knee_force = parameters.knee_force_newtons;
    const double outer_damping = parameters.damping_above_knee_newton_seconds_per_meter;
    for (const double value : {stiffness, inner_damping, knee_force, outer_damping}) {
        if (!(value > 0.0) || !std::isfinite(value)) {
            Reject(what + " needs four finite positive constants");
        }
    }
    if (!std::isfinite(stiffness / inner_damping) || !std::isfinite(stiffness / outer_damping) ||
        !std::isfinite(knee_force / inner_damping)) {
        Reject(what +
               " has a stiffness-to-damping ratio or knee velocity outside "
               "the finite binary64 range");
    }
}

void RequireValidParameters(const PointToPointLinearSpringDamper& element,
                            const std::string& what) {
    const auto& parameters = element.parameters;
    if (!(parameters.nominal_length_meters > 0.0) ||
        !std::isfinite(parameters.nominal_length_meters) ||
        !std::isfinite(parameters.stiffness_newtons_per_meter) ||
        parameters.stiffness_newtons_per_meter < 0.0 ||
        !std::isfinite(parameters.damping_newton_seconds_per_meter) ||
        parameters.damping_newton_seconds_per_meter < 0.0) {
        Reject(what +
               " needs finite positive nominal length and finite "
               "non-negative stiffness and damping");
    }
}

void RequireValidParameters(const PointToPointHystereticSpring& element, const std::string& what) {
    const auto& parameters = element.parameters;
    if (!(parameters.nominal_length_meters > 0.0) ||
        !std::isfinite(parameters.nominal_length_meters) ||
        !std::isfinite(parameters.stiffness_newtons_per_meter) ||
        parameters.stiffness_newtons_per_meter < 0.0 ||
        !std::isfinite(parameters.hysteresis_ratio) || parameters.hysteresis_ratio < 0.0 ||
        parameters.hysteresis_ratio > 1.0 ||
        !(parameters.hysteresis_transition_speed_meters_per_second > 0.0) ||
        !std::isfinite(parameters.hysteresis_transition_speed_meters_per_second)) {
        Reject(what +
               " needs finite positive nominal length and transition speed, "
               "non-negative stiffness and hysteresis ratio in [0, 1]");
    }
}

void RequireValidParameters(const SaturatedPiecewiseLinearDamper& element,
                            const std::string& what) {
    (void)AxisIndex(element.axis);
    ValidateSaturatedDamperCurve(element, what);
}

void RequireValidParameters(const ReferenceFrameLinearBushing& element, const std::string& what) {
    const auto& parameters = element.parameters;
    RequirePassive(parameters.rotational_damping_newton_meter_seconds_per_radian,
                   what + " rotational damping");
    RequirePassive(parameters.translational_stiffness_newtons_per_meter,
                   what + " translational stiffness");
    RequirePassive(parameters.translational_damping_newton_seconds_per_meter,
                   what + " translational damping");
}

void RequireValidParameters(const PointPlaneContact& element, const std::string& what) {
    const auto& parameters = element.parameters;
    if (!std::isfinite(parameters.normal_stiffness_newtons_per_meter) ||
        parameters.normal_stiffness_newtons_per_meter <= 0.0) {
        Reject(what + " needs finite positive normal stiffness");
    }
    if (!std::isfinite(parameters.normal_damping_newton_seconds_per_meter) ||
        parameters.normal_damping_newton_seconds_per_meter < 0.0) {
        Reject(what + " needs finite non-negative normal damping");
    }
    if (!std::isfinite(parameters.damping_transition_depth_meters) ||
        parameters.damping_transition_depth_meters <= 0.0) {
        Reject(what + " needs a finite positive damping transition depth");
    }
    if (!std::isfinite(parameters.friction_coefficient) || parameters.friction_coefficient < 0.0) {
        Reject(what + " needs a finite non-negative friction coefficient");
    }
    if (!std::isfinite(parameters.friction_transition_speed_meters_per_second) ||
        parameters.friction_transition_speed_meters_per_second <= 0.0) {
        Reject(what + " needs a finite positive friction transition speed");
    }
}

void RequireValidParameters(const RevoluteSpringDamper& element, const std::string& what) {
    RequireRotationalStiffnessAndDamping(element.parameters, what);
}

void RequireValidParameters(const PrescribedForce& element, const std::string& what) {
    const auto& direction = element.parameters.direction_in_reference_frame;
    if (!direction.allFinite() || direction.isZero(0.0))
        Reject(what + " needs a finite nonzero direction_in_reference_frame");
}

// Each force is given for the reference end. The opposite end receives its negative.
// A line force or a pure couple needs no additional moment.
struct ReferenceForce {
    Eigen::Vector3d force_in_reference;
};
struct LineForce {
    Eigen::Vector3d force_in_world;
};
struct PureCouple {
    Eigen::Vector3d moment_in_world;
};
struct ForceAndCouple {
    Eigen::Vector3d force_in_reference;
    Eigen::Vector3d couple_in_world;
};

template <class Load>
struct SeriesForce {
    Load load;
    double series_force_derivative;
};

ReferenceForce CalcForce(const TranslationalSpringDamper& element, const RelativeMotion& motion,
                         const Eigen::Vector3d& nominal_force) {
    const auto& parameters = element.parameters;
    // The opposite end moving away from the reference end in the reference
    // frame's own axes stretches the element, and the force on the
    // reference end follows it: the element pulls its reference end toward
    // the opposite one.
    return {parameters.stiffness_newtons_per_meter.cwiseProduct(
                motion.displacement_in_reference_frame_meters) +
            parameters.damping_newton_seconds_per_meter.cwiseProduct(
                motion.velocity_in_reference_frame_meters_per_second) +
            nominal_force};
}

PureCouple CalcForce(const RollSpringDamperCouple& element, const RelativeMotion& motion) {
    const auto& parameters = element.parameters;
    // The linear roll coordinate is the (2,1) entry of the relative
    // rotation in Eigen's zero-based indexing — the third row, second
    // column — which is sin(roll) for a pure roll and equals the roll angle
    // to first order.
    const double roll = motion.rotation_of_opposite_in_reference(2, 1);
    const double roll_rate = motion.angular_velocity_in_reference_frame_radians_per_second.x();
    const double moment = parameters.stiffness_newton_meters_per_radian * roll +
                          parameters.damping_newton_meter_seconds_per_radian * roll_rate;
    // A moment about the reference frame's own first axis, taken to the
    // world. It is already a moment in physical space; no attitude map is
    // involved.
    return {motion.rotation_of_reference_in_world * Eigen::Vector3d(moment, 0.0, 0.0)};
}

SeriesForce<ReferenceForce> CalcForce(const SeriesSpringViscousDamper& element,
                                      const RelativeMotion& motion, double force) {
    const auto& parameters = element.parameters;
    const int axis = AxisIndex(element.axis);
    const double velocity = motion.velocity_in_reference_frame_meters_per_second[axis];
    // dF/dt = K v - (K/C) F. The state is the force itself, because the
    // spring and the damper share it while their deflections differ.
    const double series_force_derivative =
        parameters.series_stiffness_newtons_per_meter * velocity -
        (parameters.series_stiffness_newtons_per_meter /
         parameters.series_damping_newton_seconds_per_meter) * force;
    Eigen::Vector3d force_in_reference = Eigen::Vector3d::Zero();
    force_in_reference[axis] = force;
    return {{force_in_reference}, series_force_derivative};
}

SeriesForce<LineForce> CalcForce(const PointToPointSeriesSpringBilinearDamper& element,
                                const RelativeMotion& motion, double force) {
    const auto [length, length_rate] = CalcPointToPointMotion(motion, element.name);
    const Eigen::Vector3d direction_in_world = motion.displacement_in_world_meters / length;
    const auto& parameters = element.parameters;
    const double series_force_derivative =
        parameters.series_stiffness_newtons_per_meter *
        (length_rate - InverseBilinearDamping(parameters, force));
    return {{force * direction_in_world}, series_force_derivative};
}

LineForce CalcForce(const PointToPointLinearSpringDamper& element, const RelativeMotion& motion) {
    const auto observation = EvaluateLinearPointToPoint(element, motion);
    return {observation.force_newtons *
            (motion.displacement_in_world_meters / observation.length_meters)};
}

LineForce CalcForce(const PointToPointHystereticSpring& element, const RelativeMotion& motion,
                    double nominal_force) {
    const auto observation = EvaluateHystereticPointToPoint(element, nominal_force, motion);
    return {observation.force_newtons *
            (motion.displacement_in_world_meters / observation.length_meters)};
}

ReferenceForce CalcForce(const SaturatedPiecewiseLinearDamper& element,
                         const RelativeMotion& motion) {
    const int axis = AxisIndex(element.axis);
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    force[axis] = EvaluateValidatedSaturatedDamperCurve(
        element, motion.velocity_in_reference_frame_meters_per_second[axis]);
    return {force};
}

ForceAndCouple CalcForce(const ReferenceFrameLinearBushing& element, const RelativeMotion& motion) {
    const auto& parameters = element.parameters;
    const auto& stiffness = parameters.translational_stiffness_newtons_per_meter;
    const auto& damping = parameters.translational_damping_newton_seconds_per_meter;
    const Eigen::Vector3d force =
        stiffness.cwiseProduct(motion.displacement_in_reference_frame_meters) +
        damping.cwiseProduct(motion.velocity_in_reference_frame_meters_per_second);
    const Eigen::Vector3d moment =
        motion.rotation_of_reference_in_world *
        parameters.rotational_damping_newton_meter_seconds_per_radian.cwiseProduct(
            motion.angular_velocity_in_reference_frame_radians_per_second);
    return {force, moment};
}

ReferenceForce CalcForce(const PointPlaneContact& element, const RelativeMotion& motion) {
    return {EvaluatePointPlaneContact(element, motion).force_in_reference};
}

PureCouple CalcForce(const RevoluteSpringDamper& element, const RelativeMotion& motion,
                     double torque) {
    return {-torque * (motion.rotation_of_reference_in_world * element.unit_axis_in_parent_frame)};
}

ReferenceForce CalcForce(const PrescribedForce& element, double force_newtons) {
    return {-force_newtons * element.parameters.direction_in_reference_frame};
}

double SteadyForce(const SeriesSpringViscousDamper& element, const RelativeMotion& motion) {
    return element.parameters.series_damping_newton_seconds_per_meter *
           motion.velocity_in_reference_frame_meters_per_second[AxisIndex(element.axis)];
}

double SteadyForce(const PointToPointSeriesSpringBilinearDamper& element,
                   const RelativeMotion& motion) {
    const auto line = CalcPointToPointMotion(motion, element.name);
    return BilinearDamping(element.parameters, line.length_rate_meters_per_second);
}

template <class Element>
int FindOrdinal(const VehicleForceElementCollection& collection, std::string_view name) {
    int ordinal = 0;
    const auto find = [&]<class FamilyElement>(const std::vector<FamilyElement>& elements) {
        if constexpr (std::same_as<Element, FamilyElement>) {
            const auto found = std::ranges::find(elements, name, &FamilyElement::name);
            if (found == elements.end())
                Reject("no " + std::string(kForceFamily<Element>.name) + " is named '" +
                       std::string(name) + "'");
            ordinal = static_cast<int>(found - elements.begin());
        }
    };
    VisitForceElementFamilies(find, collection);
    return ordinal;
}

}  // namespace

VehicleForcePlan::VehicleForcePlan(
    const MultibodyModel& model, VehicleForceElementCollection collection)
    : model_(&model), elements_(std::move(collection)) {
    if (!model.is_finalized()) {
        throw std::logic_error(
            "VehicleForcePlan requires a finalized multibody model");
    }
    const auto validation_context = model.CreateDefaultContext();
    std::unordered_set<std::string> names;
    const auto validate = [&]<class Element>(std::vector<Element>& elements) {
        for (std::size_t index = 0; index < elements.size(); ++index) {
            auto& element = elements[index];
            const std::string what =
                ElementDescription(kForceFamily<Element>.name, index, element.name);
            try {
                RequireUniqueName(element.name, what, &names);
                if (element.reference_end.frame == element.opposite_end.frame) {
                    Reject(what + " names one frame as both of its ends");
                }
                RequireValidParameters(element, what);
                if constexpr (std::same_as<Element, RevoluteSpringDamper>) {
                    const auto& p = element.parameters;
                    revolute_spring_damper_inputs_.push_back({
                        {p.nominal_angle_radians, what + ".nominal_angle_radians",
                         required_step_times_seconds_},
                        {p.additional_torque_newton_meters,
                         what + ".additional_torque_newton_meters", required_step_times_seconds_}});
                    const auto* curve = std::get_if<TimeCurve>(&p.nominal_angle_radians);
                    if (curve && p.damping_newton_meter_seconds_per_radian != 0.0) {
                        auto& inputs = revolute_spring_damper_inputs_.back();
                        const auto record_jump = [&](double time, std::optional<double>& jump) {
                            if (inputs.nominal_angle.Evaluate(time).derivative_per_second == 0.0)
                                return;
                            jump = RoundStepTimeToNanosecond(time);
                            rate_jump_times_seconds_.push_back(*jump);
                        };
                        record_jump(curve->points.front().time_seconds, inputs.first_rate_jump);
                        record_jump(curve->points.back().time_seconds, inputs.last_rate_jump);
                    }
                } else if constexpr (std::same_as<Element, PrescribedForce>) {
                    auto& direction = element.parameters.direction_in_reference_frame;
                    direction = direction.stableNormalized();
                    prescribed_force_amplitudes_.emplace_back(
                        element.parameters.force_newtons, what + ".force_newtons",
                        required_step_times_seconds_);
                }
                body_wrench_count_ += CountBodyEnds(
                    model, *validation_context, element.reference_end, element.opposite_end);
            } catch (const std::invalid_argument& error) {
                throw ForceElementValidationError(element.name, error.what());
            }
        }
    };
    VisitForceElementFamilies(validate, elements_);
    for (auto* times : {&required_step_times_seconds_, &rate_jump_times_seconds_}) {
        std::ranges::sort(*times);
        times->erase(std::unique(times->begin(), times->end()), times->end());
    }
}

int VehicleForcePlan::FindTranslationalSpringDamperOrdinal(std::string_view name) const {
    return FindOrdinal<TranslationalSpringDamper>(elements_, name);
}

int VehicleForcePlan::FindSeriesSpringViscousDamperOrdinal(std::string_view name) const {
    return FindOrdinal<SeriesSpringViscousDamper>(elements_, name);
}

int VehicleForcePlan::FindPointToPointSeriesSpringBilinearDamperOrdinal(
    std::string_view name) const {
    return FindOrdinal<PointToPointSeriesSpringBilinearDamper>(elements_, name);
}

int VehicleForcePlan::FindPointToPointHystereticSpringOrdinal(std::string_view name) const {
    return FindOrdinal<PointToPointHystereticSpring>(elements_, name);
}

double VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(
    const SaturatedPiecewiseLinearDamper& damper,
    double relative_velocity_meters_per_second) {
    const std::string what =
        ElementDescription(kForceFamily<SaturatedPiecewiseLinearDamper>.name, 0, damper.name);
    ValidateSaturatedDamperCurve(damper, what);
    if (!std::isfinite(relative_velocity_meters_per_second)) {
        Reject(what + " was queried at a non-finite relative velocity");
    }
    return EvaluateValidatedSaturatedDamperCurve(
        damper, relative_velocity_meters_per_second);
}

std::string_view VehicleForcePlan::point_to_point_linear_spring_damper_name(int ordinal) const {
    if (ordinal < 0 || ordinal >= point_to_point_linear_spring_damper_count()) {
        throw std::out_of_range("point-to-point linear spring-damper ordinal");
    }
    return elements_.point_to_point_linear_spring_dampers[static_cast<std::size_t>(ordinal)].name;
}

void VehicleForcePlan::CalcPointToPointLinearSpringDamperObservations(
    const MultibodyEvaluationContext& context,
    std::span<PointToPointLinearSpringDamperObservation> observations) const {
    if (observations.size() != elements_.point_to_point_linear_spring_dampers.size()) {
        Reject("the point-to-point linear observation output has the wrong length");
    }
    for (std::size_t index = 0; index < observations.size(); ++index) {
        const auto& element = elements_.point_to_point_linear_spring_dampers[index];
        const RelativeMotion motion =
            CalcRelativeMotion(*model_, context, element.reference_end, element.opposite_end);
        observations[index] = EvaluateLinearPointToPoint(element, motion);
    }
}

std::string_view VehicleForcePlan::point_to_point_hysteretic_spring_name(int ordinal) const {
    if (ordinal < 0 || ordinal >= point_to_point_hysteretic_spring_count()) {
        throw std::out_of_range("point-to-point hysteretic spring ordinal");
    }
    return elements_.point_to_point_hysteretic_springs[static_cast<std::size_t>(ordinal)].name;
}

void VehicleForcePlan::CalcPointToPointHystereticSpringObservations(
    const MultibodyEvaluationContext& context,
    const Eigen::Ref<const Eigen::VectorXd>& nominal_forces,
    std::span<PointToPointHystereticSpringObservation> observations) const {
    if (nominal_forces.size() != nominal_force_component_count()) {
        Reject("the nominal force vector has the wrong length");
    }
    if (observations.size() != elements_.point_to_point_hysteretic_springs.size()) {
        Reject("the point-to-point hysteretic observation output has the wrong length");
    }
    for (std::size_t index = 0; index < observations.size(); ++index) {
        const auto& element = elements_.point_to_point_hysteretic_springs[index];
        const RelativeMotion motion =
            CalcRelativeMotion(*model_, context, element.reference_end, element.opposite_end);
        observations[index] = EvaluateHystereticPointToPoint(
            element, nominal_forces[hysteretic_spring_nominal_force_component(static_cast<int>(index))],
            motion);
    }
}

std::string_view VehicleForcePlan::point_plane_contact_name(int ordinal) const {
    if (ordinal < 0 || ordinal >= point_plane_contact_count()) {
        throw std::out_of_range("point-plane contact ordinal");
    }
    return elements_.point_plane_contacts[static_cast<std::size_t>(ordinal)].name;
}

void VehicleForcePlan::CalcPointPlaneContactObservations(
    const MultibodyEvaluationContext& context,
    std::span<PointPlaneContactObservation> observations) const {
    if (observations.size() != elements_.point_plane_contacts.size()) {
        Reject("the point-plane contact observation output has the wrong length");
    }
    for (std::size_t index = 0; index < observations.size(); ++index) {
        const auto& element = elements_.point_plane_contacts[index];
        const RelativeMotion motion =
            CalcRelativeMotion(*model_, context, element.reference_end, element.opposite_end);
        const auto load = EvaluatePointPlaneContact(element, motion);
        const auto& force = load.force_in_reference;
        observations[index] = {load.penetration, load.penetration_rate, load.slip_speed, force.z(),
                               force.head<2>().norm(),
                               -(motion.rotation_of_reference_in_world * force)};
    }
}

std::string_view VehicleForcePlan::revolute_spring_damper_name(int ordinal) const {
    if (ordinal < 0 || ordinal >= revolute_spring_damper_count()) {
        throw std::out_of_range("revolute spring-damper ordinal");
    }
    return elements_.revolute_spring_dampers[static_cast<std::size_t>(ordinal)].name;
}

bool VehicleForcePlan::has_revolute_spring_damper_curves() const {
    return std::ranges::any_of(elements_.revolute_spring_dampers, [](const auto& element) {
        const auto& p = element.parameters;
        return std::holds_alternative<TimeCurve>(p.nominal_angle_radians) ||
               std::holds_alternative<TimeCurve>(p.additional_torque_newton_meters);
    });
}

RevoluteSpringDamperObservation VehicleForcePlan::EvaluateRevoluteSpringDamper(
    double time_seconds, const MultibodyEvaluationContext& context, std::size_t index,
    std::optional<double> interval_start_seconds) const {
    const auto& element = elements_.revolute_spring_dampers[index];
    const auto& inputs = revolute_spring_damper_inputs_[index];
    const auto [angle, speed] = RevoluteAngleAndSpeed(*model_, context, element.joint);
    const auto& p = element.parameters;
    const auto nominal = [&]() -> TimeFunctionSample {
        double time = time_seconds;
        if (interval_start_seconds && (inputs.first_rate_jump || inputs.last_rate_jump)) {
            const auto& points = std::get<TimeCurve>(p.nominal_angle_radians).points;
            // The step clock can put the interior side just outside the stated table.
            // Use the slope at that endpoint, without shifting the rest of the spline.
            if (inputs.first_rate_jump) {
                if (*interval_start_seconds < *inputs.first_rate_jump)
                    return {points.front().value, 0.0};
                time = std::max(time, points.front().time_seconds);
            }
            if (inputs.last_rate_jump) {
                if (*interval_start_seconds >= *inputs.last_rate_jump)
                    return {points.back().value, 0.0};
                time = std::min(time, points.back().time_seconds);
            }
        }
        return inputs.nominal_angle.Evaluate(time);
    }();
    const double additional = inputs.additional_torque.Evaluate(time_seconds).value;
    const double torque =
        additional + p.stiffness_newton_meters_per_radian * (nominal.value - angle) -
        p.damping_newton_meter_seconds_per_radian * (speed - nominal.derivative_per_second);
    return {nominal.value, nominal.derivative_per_second, additional, torque};
}

void VehicleForcePlan::CalcRevoluteSpringDamperObservations(
    double time_seconds, const MultibodyEvaluationContext& context,
    std::span<RevoluteSpringDamperObservation> observations) const {
    if (observations.size() != revolute_spring_damper_inputs_.size())
        Reject("the revolute spring-damper observation output has the wrong length");
    for (std::size_t index = 0; index < observations.size(); ++index)
        observations[index] = EvaluateRevoluteSpringDamper(time_seconds, context, index, std::nullopt);
}

std::string_view VehicleForcePlan::prescribed_force_name(int ordinal) const {
    return elements_.prescribed_forces.at(ordinal).name;
}

void VehicleForcePlan::CalcPrescribedForceObservations(
    double time_seconds, const MultibodyEvaluationContext& context,
    std::span<PrescribedForceObservation> observations) const {
    if (observations.size() != prescribed_force_amplitudes_.size())
        Reject("the prescribed force observation output has the wrong length");
    for (std::size_t index = 0; index < observations.size(); ++index) {
        const auto& element = elements_.prescribed_forces[index];
        const double amplitude = prescribed_force_amplitudes_[index].Evaluate(time_seconds).value;
        const auto reference = model_->CalcPoseInWorld(context, element.reference_end.frame);
        const auto opposite = model_->CalcPoseInWorld(context, element.opposite_end.frame);
        const auto load = CalcForce(element, amplitude);
        observations[index] = {amplitude, -(reference.rotation() * load.force_in_reference),
                               opposite.translation()};
    }
}

Eigen::MatrixXd VehicleForcePlan::CalcElasticDeformationJacobian(
    const MultibodyEvaluationContext& context) const {
    const int nv = model_->num_generalized_velocities();
    const int max_rows =
        3 * (translational_spring_damper_count() + reference_frame_linear_bushing_count()) +
        point_to_point_linear_spring_damper_count() + point_to_point_hysteretic_spring_count() +
        roll_spring_damper_couple_count() + revolute_spring_damper_count();
    Eigen::MatrixXd rates(max_rows, nv);
    int row = 0;

    Eigen::MatrixXd reference_turn(3, nv), reference_move(3, nv);
    Eigen::MatrixXd opposite_turn(3, nv), opposite_move(3, nv);
    const auto end_motion = [&](const ForceElementEnd& end, Eigen::MatrixXd& turn,
                                Eigen::MatrixXd& move) {
        if (const auto point = model_->CalcFrameOriginAsBodyFixedPoint(context, end.frame)) {
            model_->CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                context, point->body, point->position_in_body_frame_meters, &turn, &move);
        } else {
            turn.setZero();
            move.setZero();
        }
    };
    const auto motion_of = [&](const auto& element) {
        end_motion(element.reference_end, reference_turn, reference_move);
        end_motion(element.opposite_end, opposite_turn, opposite_move);
        return CalcRelativeMotion(*model_, context, element.reference_end, element.opposite_end);
    };

    const auto along_axes = [&](const auto& element, const Eigen::Vector3d& stiffness) {
        const auto motion = motion_of(element);
        for (int i = 0; i < 3; ++i) {
            if (stiffness[i] > 0.0) {
                // The measuring axis turns with the reference frame.
                const auto axis = motion.rotation_of_reference_in_world.col(i);
                rates.row(row++) =
                    axis.transpose() * (opposite_move - reference_move) +
                    axis.cross(motion.displacement_in_world_meters).transpose() * reference_turn;
            }
        }
    };
    for (const auto& element : elements_.translational_spring_dampers) {
        along_axes(element, element.parameters.stiffness_newtons_per_meter);
    }
    for (const auto& element : elements_.reference_frame_linear_bushings) {
        along_axes(element, element.parameters.translational_stiffness_newtons_per_meter);
    }
    const auto along_line = [&](const auto& element) {
        if (element.parameters.stiffness_newtons_per_meter > 0.0) {
            const auto motion = motion_of(element);
            const double length = CalcPointToPointMotion(motion, element.name).length_meters;
            rates.row(row++) = (motion.displacement_in_world_meters / length).transpose() *
                               (opposite_move - reference_move);
        }
    };
    for (const auto& element : elements_.point_to_point_linear_spring_dampers) {
        along_line(element);
    }
    for (const auto& element : elements_.point_to_point_hysteretic_springs) {
        along_line(element);
    }
    for (const auto& element : elements_.roll_spring_damper_couples) {
        if (element.parameters.stiffness_newton_meters_per_radian > 0.0) {
            // The spring measures z_ref dot y_opp. The damper reads relative angular speed.
            const auto motion = motion_of(element);
            const auto& reference = motion.rotation_of_reference_in_world;
            const Eigen::Vector3d y = reference * motion.rotation_of_opposite_in_reference.col(1);
            rates.row(row++) = y.cross(reference.col(2)).transpose() *
                               (opposite_turn - reference_turn);
        }
    }
    for (const auto& element : elements_.revolute_spring_dampers) {
        if (element.parameters.stiffness_newton_meters_per_radian > 0.0) {
            rates.row(row).setZero();
            rates(row++, model_->GetJointVelocityRange(element.joint).start()) = 1.0;
        }
    }
    rates.conservativeResize(row, Eigen::NoChange);
    return rates;
}

Eigen::VectorXd VehicleForcePlan::CalcSteadySeriesForces(
    const MultibodyEvaluationContext& context) const {
    Eigen::VectorXd forces(series_spring_damper_force_state_count());
    Eigen::Index state_index = 0;
    const auto steady_forces = [&]<class Element>(const std::vector<Element>& elements) {
        if constexpr (kForceFamily<Element>.series_force_states == 1) {
            for (const auto& element : elements) {
                forces[state_index++] = SteadyForce(element, CalcRelativeMotion(
                    *model_, context, element.reference_end, element.opposite_end));
            }
        }
    };
    VisitForceElementFamilies(steady_forces, elements_);
    return forces;
}

void VehicleForcePlan::CalcAppliedForces(
    double time_seconds,
    const MultibodyEvaluationContext& context,
    const Eigen::Ref<const Eigen::VectorXd>& series_forces,
    const Eigen::Ref<const Eigen::VectorXd>& nominal_forces,
    std::span<AppliedBodyWrench> body_wrenches,
    Eigen::Ref<Eigen::VectorXd> series_force_derivatives,
    std::optional<double> interval_start_seconds) const {
    if (series_forces.size() != series_spring_damper_force_state_count()) {
        Reject("the series force state has the wrong length; nothing was "
               "written");
    }
    if (nominal_forces.size() != nominal_force_component_count()) {
        Reject("the nominal force vector has the wrong length; nothing was "
               "written");
    }
    if (static_cast<int>(body_wrenches.size()) != body_wrench_count()) {
        Reject("the wrench output has the wrong length; nothing was written");
    }
    if (series_force_derivatives.size() !=
        series_spring_damper_force_state_count()) {
        Reject("the state derivative output has the wrong length; nothing was "
               "written");
    }

    std::size_t slot = 0;
    const FrameHandle world = model_->world_frame();
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const auto apply_at = [&](const ForceElementEnd& end, const Eigen::Vector3d& force,
                              const Eigen::Vector3d& moment) {
        if (const auto point = model_->CalcFrameOriginAsBodyFixedPoint(context, end.frame)) {
            body_wrenches[slot++] = AppliedBodyWrench{
                point->body, point->position_in_body_frame_meters, world, moment, force};
        }
    };
    const auto apply = [&]<class Load>(const auto& element, const RelativeMotion& motion,
                                      const Load& load) {
        if constexpr (std::same_as<Load, LineForce>) {
            apply_at(element.reference_end, load.force_in_world, zero);
            apply_at(element.opposite_end, -load.force_in_world, zero);
        } else if constexpr (std::same_as<Load, PureCouple>) {
            apply_at(element.reference_end, zero, load.moment_in_world);
            apply_at(element.opposite_end, zero, -load.moment_in_world);
        } else {
            // A force acting along the reference axes may be oblique to the line
            // between the ends. Its additional moment belongs at the reference end.
            const Eigen::Vector3d force =
                motion.rotation_of_reference_in_world * load.force_in_reference;
            Eigen::Vector3d reference_moment = motion.displacement_in_world_meters.cross(force);
            Eigen::Vector3d opposite_moment = zero;
            if constexpr (std::same_as<Load, ForceAndCouple>) {
                reference_moment += load.couple_in_world;
                opposite_moment -= load.couple_in_world;
            }
            apply_at(element.reference_end, force, reference_moment);
            apply_at(element.opposite_end, -force, opposite_moment);
        }
    };

    Eigen::Index nominal_index = 0, state_index = 0;
    const auto apply_forces = [&]<class Element>(const std::vector<Element>& elements) {
        constexpr int nominal_components = kForceFamily<Element>.nominal_force_components;
        for (std::size_t index = 0; index < elements.size(); ++index) {
            const auto& element = elements[index];
            const auto motion = CalcRelativeMotion(
                *model_, context, element.reference_end, element.opposite_end);
            if constexpr (kForceFamily<Element>.series_force_states == 1) {
                const auto [load, series_force_derivative] =
                    CalcForce(element, motion, series_forces[state_index]);
                series_force_derivatives[state_index++] = series_force_derivative;
                apply(element, motion, load);
            } else if constexpr (nominal_components == 3) {
                const auto preload = nominal_forces.segment<nominal_components>(nominal_index);
                apply(element, motion, CalcForce(element, motion, preload));
            } else if constexpr (nominal_components == 1) {
                apply(element, motion, CalcForce(element, motion, nominal_forces[nominal_index]));
            } else if constexpr (std::same_as<Element, RevoluteSpringDamper>) {
                const auto load = EvaluateRevoluteSpringDamper(
                    time_seconds, context, index, interval_start_seconds);
                apply(element, motion, CalcForce(element, motion, load.torque_newton_metres));
            } else if constexpr (std::same_as<Element, PrescribedForce>) {
                const double amplitude =
                    prescribed_force_amplitudes_[index].Evaluate(time_seconds).value;
                apply(element, motion, CalcForce(element, amplitude));
            } else {
                apply(element, motion, CalcForce(element, motion));
            }
            nominal_index += nominal_components;
        }
    };
    VisitForceElementFamilies(apply_forces, elements_);
}

}  // namespace orvd::forces
