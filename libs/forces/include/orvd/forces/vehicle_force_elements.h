#pragma once

#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Core>

#include "orvd/forces/time_function.h"
#include "orvd/multibody_model/multibody_model_handles.h"

// Vehicle force elements are named by their constitutive law.
//
// Most elements name two frames. A revolute spring-damper names a joint
// and applies equal and opposite pure couples to the two bodies it connects.
// The constitutive frame and the wrench application points depend on the family.
// Translational springs, fixed-axis series elements, clipped dampers, bushings,
// point-plane contacts and prescribed forces apply an additional moment at the reference end.
// Point-to-point elements act along the line joining their attachment points
// without an additional couple.

namespace orvd::forces {

// Files and the service use kind_word. Diagnostics use name. Both counts are per element.
struct ForceFamily {
    std::string_view kind_word;
    std::string_view name;
    int nominal_force_components;
    int series_force_states;
};

// Which axis of the reference frame an element acts along, for the families
// that act along exactly one. Stating it as a choice rather than as a vector of
// which two entries happen to be zero keeps the number of internal state
// components a property of the family instead of a property of the data.
enum class ForceElementAxis { kLongitudinal, kLateral, kVertical };

// Each end is a frame on the world or a rigid body. For a body end, the
// model resolves the carrier and the point of application in its current
// context when the wrench is emitted.
struct ForceElementEnd {
    multibody_model::FrameHandle frame;
};

// A spring and a viscous damper in parallel, acting between two frames, with a
// diagonal stiffness and damping in the reference frame.
//
// The nominal force is not here. It is a per-instance startup quantity that a
// resolved start-up state supplies to a context, not part of what the vehicle
// is, so the plan reads it from the context each evaluation.
struct TranslationalSpringDamperParameters {
    static constexpr ForceFamily kFamily{
        "translational_spring_damper", "translational spring-damper", 3, 0};

    Eigen::Vector3d stiffness_newtons_per_meter{Eigen::Vector3d::Zero()};
    Eigen::Vector3d damping_newton_seconds_per_meter{Eigen::Vector3d::Zero()};
};

// A linear spring and viscous damper acting as a pure couple about the
// reference frame's own first axis.
//
// The roll coordinate is the (2,1) entry of the rotation of the opposite frame
// in the reference frame — Eigen's zero-based indexing, so the third row and
// second column — which is the sine of the roll angle for a pure roll and
// agrees with the roll angle to first order. The rate is the first component of
// the relative angular velocity in the reference frame. The moment this
// produces is already a moment in physical space: it is not a generalized force
// conjugate to an Euler angle and does not pass through any attitude map.
struct RollSpringDamperCoupleParameters {
    static constexpr ForceFamily kFamily{
        "roll_spring_damper_couple", "roll spring-damper couple", 0, 0};

    double stiffness_newton_meters_per_radian{0.0};
    double damping_newton_meter_seconds_per_radian{0.0};
};

// A spring in series with a viscous damper, acting along one axis.
//
// The force is not an algebraic function of the relative motion: the spring and
// the damper share it while their deflections differ, which makes the force
// itself a state,
//
//     dF/dt = stiffness * relative velocity - (stiffness / damping) * F
//
// with time constant damping / stiffness. The series families carry their force
// states in the system's third continuous-state block.
struct SeriesSpringViscousDamperParameters {
    static constexpr ForceFamily kFamily{
        "series_spring_viscous_damper", "series spring-viscous damper", 0, 1};

    double series_stiffness_newtons_per_meter{0.0};
    double series_damping_newton_seconds_per_meter{0.0};
};

// A linear spring in series with an odd bilinear damper, acting along the
// instantaneous line between its two attachment points. Positive force pulls
// the points together; neither endpoint carries an additional couple.
//
// The damping slopes below and above the positive knee force are C and C2.
// The inverse damping law is F/C inside the knee, and
// sign(F) * (Fb/C + (abs(F) - Fb)/C2) outside it. The tensile force F is the
// state, with dF/dt = K * (length_rate - inverse_damping(F)).
struct PointToPointSeriesSpringBilinearDamperParameters {
    static constexpr ForceFamily kFamily{"point_to_point_series_spring_bilinear_damper",
                                         "point-to-point series spring-bilinear damper", 0, 1};

    double series_stiffness_newtons_per_meter{0.0};
    double damping_below_knee_newton_seconds_per_meter{0.0};
    double knee_force_newtons{0.0};
    double damping_above_knee_newton_seconds_per_meter{0.0};
};

// A linear spring and viscous damper in parallel along the instantaneous line
// between two attachment points. Positive force pulls the points together:
// F = stiffness * (length - nominal_length) + damping * length_rate.
// Both forces act at their attachment points without an additional couple.
struct PointToPointLinearSpringDamperParameters {
    static constexpr ForceFamily kFamily{
        "point_to_point_linear_spring_damper", "point-to-point linear spring-damper", 0, 0};

    double nominal_length_meters{0.0};
    double stiffness_newtons_per_meter{0.0};
    double damping_newton_seconds_per_meter{0.0};
};

// A point-to-point spring with velocity-regularized hysteresis. With extension
// x, length rate v and nominal force F0, which comes from the context, the
// spring force is S = k*x + F0 and F = S + eta*abs(S)*clamp(v/epsilon, -1, 1).
// Positive force pulls the attachment points together. No internal state.
struct PointToPointHystereticSpringParameters {
    static constexpr ForceFamily kFamily{
        "point_to_point_hysteretic_spring", "point-to-point hysteretic spring", 1, 0};

    double nominal_length_meters{0.0};
    double stiffness_newtons_per_meter{0.0};
    double hysteresis_ratio{0.0};
    double hysteresis_transition_speed_meters_per_second{0.0};
};

// A damper whose force law is a piecewise linear odd function of the relative
// velocity along one axis, saturating outside the stated range.
//
// The curve is stated by its breakpoints for non-negative velocity, starting at
// the origin; the negative half is its odd reflection and is not written down,
// so a table cannot be asymmetric by transcription. Beyond the last breakpoint
// the force holds at that breakpoint's value.
struct SaturatedPiecewiseLinearDamperPoint {
    double relative_velocity_meters_per_second{0.0};
    double force_newtons{0.0};
};

struct SaturatedPiecewiseLinearDamperParameters {
    static constexpr ForceFamily kFamily{
        "saturated_piecewise_linear_damper", "saturated piecewise-linear damper", 0, 0};

    // Strictly ascending in velocity, with finite non-negative force and the
    // first point at zero velocity and zero force.
    std::vector<SaturatedPiecewiseLinearDamperPoint> curve;
};

// A bushing with diagonal translational stiffness, translational damping and
// rotational damping expressed in the reference frame. Translation and its
// derivative are measured in that rotating frame; rotational damping uses the
// physical relative angular velocity, without an Euler-angle rate map.
//
// Forces act at the two attachment points. The reference end also carries
// (p_opposite - p_reference) x force_on_reference. The rotational damping
// moment acts as an equal-and-opposite couple on the two bodies.
struct ReferenceFrameLinearBushingParameters {
    static constexpr ForceFamily kFamily{
        "reference_frame_linear_bushing", "reference-frame linear bushing", 0, 0};

    Eigen::Vector3d translational_stiffness_newtons_per_meter{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d translational_damping_newton_seconds_per_meter{
        Eigen::Vector3d::Zero()};
    Eigen::Vector3d rotational_damping_newton_meter_seconds_per_radian{
        Eigen::Vector3d::Zero()};
};

// The reference frame's xy-plane bounds the solid on its +z side.
// The opposite frame's origin is the material point in contact.
// During penetration, normal damping increases with depth up to its full
// value and the total normal force is clipped at zero on rebound.
// At a given normal force, friction grows linearly with slip speed up to the Coulomb limit.
struct PointPlaneContactParameters {
    static constexpr ForceFamily kFamily{"point_plane_contact", "point-plane contact", 0, 0};

    double normal_stiffness_newtons_per_meter{0.0};
    double normal_damping_newton_seconds_per_meter{0.0};
    double damping_transition_depth_meters{0.0};
    double friction_coefficient{0.0};
    double friction_transition_speed_meters_per_second{0.0};
};

// T = T0(t) + k * (nominal_angle(t) - angle) - c * (angular_rate - nominal_rate(t)).
// The nominal rate is the derivative of the nominal angle. The joint angle counts
// full turns by the right-hand rule about the joint axis.
// The child receives +T about that axis and the parent receives -T.
// For k > 0, a constant T0 is equivalent to increasing the nominal angle by T0/k.
struct RevoluteSpringDamperParameters {
    static constexpr ForceFamily kFamily{
        "revolute_spring_damper", "revolute spring-damper", 0, 0};

    double stiffness_newton_meters_per_radian{0.0};
    double damping_newton_meter_seconds_per_radian{0.0};
    TimeValue nominal_angle_radians{};
    TimeValue additional_torque_newton_meters{};
};

// The opposite end receives the signed force at its origin, along a direction
// fixed in the reference frame. A world reference gives a fixed external load.
struct PrescribedForceParameters {
    static constexpr ForceFamily kFamily{"prescribed_force", "prescribed force", 0, 0};

    Eigen::Vector3d direction_in_reference_frame{Eigen::Vector3d::Zero()};
    TimeValue force_newtons{};
};

template <class Parameters>
struct BoundForceElement {
    std::string name;
    ForceElementEnd reference_end;
    ForceElementEnd opposite_end;
    Parameters parameters{};
};

template <class Parameters>
struct BoundSingleAxisForceElement {
    std::string name;
    ForceElementEnd reference_end;
    ForceElementEnd opposite_end;
    ForceElementAxis axis{ForceElementAxis::kLateral};
    Parameters parameters{};
};

template <class Parameters>
struct BoundRevoluteForceElement {
    std::string name;
    ForceElementEnd reference_end;
    ForceElementEnd opposite_end;
    multibody_model::JointHandle joint;
    Eigen::Vector3d unit_axis_in_parent_frame;
    Parameters parameters{};
};

using TranslationalSpringDamper = BoundForceElement<TranslationalSpringDamperParameters>;
using RollSpringDamperCouple = BoundForceElement<RollSpringDamperCoupleParameters>;
using SeriesSpringViscousDamper = BoundSingleAxisForceElement<SeriesSpringViscousDamperParameters>;
using PointToPointSeriesSpringBilinearDamper =
    BoundForceElement<PointToPointSeriesSpringBilinearDamperParameters>;
using PointToPointLinearSpringDamper = BoundForceElement<PointToPointLinearSpringDamperParameters>;
using PointToPointHystereticSpring = BoundForceElement<PointToPointHystereticSpringParameters>;
using SaturatedPiecewiseLinearDamper =
    BoundSingleAxisForceElement<SaturatedPiecewiseLinearDamperParameters>;
using ReferenceFrameLinearBushing = BoundForceElement<ReferenceFrameLinearBushingParameters>;
using PointPlaneContact = BoundForceElement<PointPlaneContactParameters>;
using RevoluteSpringDamper = BoundRevoluteForceElement<RevoluteSpringDamperParameters>;
using PrescribedForce = BoundForceElement<PrescribedForceParameters>;

// The mechanical definition and the bound plan group the same families by force law.
template <template <class> class Element, template <class> class SingleAxisElement,
          template <class> class RevoluteElement>
struct ForceElementFamilies {
    std::vector<Element<TranslationalSpringDamperParameters>> translational_spring_dampers;
    std::vector<Element<RollSpringDamperCoupleParameters>> roll_spring_damper_couples;
    std::vector<SingleAxisElement<SeriesSpringViscousDamperParameters>>
        series_spring_viscous_dampers;
    std::vector<Element<PointToPointSeriesSpringBilinearDamperParameters>>
        point_to_point_series_spring_bilinear_dampers;
    std::vector<Element<PointToPointLinearSpringDamperParameters>>
        point_to_point_linear_spring_dampers;
    std::vector<Element<PointToPointHystereticSpringParameters>> point_to_point_hysteretic_springs;
    std::vector<SingleAxisElement<SaturatedPiecewiseLinearDamperParameters>>
        saturated_piecewise_linear_dampers;
    std::vector<Element<ReferenceFrameLinearBushingParameters>> reference_frame_linear_bushings;
    std::vector<Element<PointPlaneContactParameters>> point_plane_contacts;
    std::vector<RevoluteElement<RevoluteSpringDamperParameters>> revolute_spring_dampers;
    std::vector<Element<PrescribedForceParameters>> prescribed_forces;
};

using VehicleForceElementCollection = ForceElementFamilies<
    BoundForceElement, BoundSingleAxisForceElement, BoundRevoluteForceElement>;

template <class Element>
inline constexpr const auto& kForceFamily = decltype(Element::parameters)::kFamily;

// Visit corresponding vectors together in evaluation order.
void VisitForceElementFamilies(auto visit, auto&... elements) {
    visit(elements.translational_spring_dampers...);
    visit(elements.roll_spring_damper_couples...);
    visit(elements.series_spring_viscous_dampers...);
    visit(elements.point_to_point_series_spring_bilinear_dampers...);
    visit(elements.point_to_point_linear_spring_dampers...);
    visit(elements.point_to_point_hysteretic_springs...);
    visit(elements.saturated_piecewise_linear_dampers...);
    visit(elements.reference_frame_linear_bushings...);
    visit(elements.point_plane_contacts...);
    visit(elements.revolute_spring_dampers...);
    visit(elements.prescribed_forces...);
}

}  // namespace orvd::forces
