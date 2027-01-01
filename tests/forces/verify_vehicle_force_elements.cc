#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/multibody_runtime/multibody_physical_parameters.h"

namespace {

using orvd::forces::ForceElementAxis;
using orvd::forces::ForceElementEnd;
using orvd::forces::PointToPointHystereticSpring;
using orvd::forces::PointToPointHystereticSpringObservation;
using orvd::forces::PointToPointLinearSpringDamper;
using orvd::forces::PointToPointLinearSpringDamperObservation;
using orvd::forces::PointToPointSeriesSpringBilinearDamper;
using orvd::forces::ReferenceFrameLinearBushing;
using orvd::forces::RollSpringDamperCouple;
using orvd::forces::SaturatedPiecewiseLinearDamper;
using orvd::forces::SaturatedPiecewiseLinearDamperPoint;
using orvd::forces::SeriesSpringViscousDamper;
using orvd::forces::TranslationalSpringDamper;
using orvd::forces::VehicleForceElementCollection;
using orvd::forces::VehicleForcePlan;
using orvd::multibody_model::AppliedBodyWrench;
using orvd::multibody_model::MultibodyModel;

static_assert(!std::is_constructible_v<
              VehicleForcePlan, MultibodyModel&&,
              VehicleForceElementCollection>);

constexpr double kMachine = std::numeric_limits<double>::epsilon();

int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (!condition) {
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    }
}

// A fixture whose two ends do not coincide, whose reference end is rotated and
// turning, and whose relative motion is non-zero along all three axes.
//
// The vehicle's default context cannot be used for this contract: every
// generalized velocity is zero, while the side-roll and clipped families also
// emit zero wrench there. That makes the virtual-power checks degenerate even
// though several attachment pairs are metres apart. A purpose-built fixture
// supplies non-zero relative motion and non-collinear attachment geometry.
struct TwoBodyFixture {
    std::unique_ptr<MultibodyModel> model;
    ForceElementEnd reference_end;
    ForceElementEnd same_body_end;
    ForceElementEnd opposite_end;
    std::unique_ptr<orvd::multibody_model::MultibodyEvaluationContext> context;

    TwoBodyFixture() : model(std::make_unique<MultibodyModel>()) {
        orvd::multibody_runtime::RigidBodyInertiaParameters inertia;
        inertia.mass_kilograms = 7.0;
        inertia.unit_inertia_moments = Eigen::Vector3d(1.3, 1.1, 0.9);
        const auto first = model->AddRigidBody("first", inertia);
        const auto second = model->AddRigidBody("second", inertia);

        orvd::multibody_runtime::FixedFramePoseParameters reference_pose;
        // A rotated reference frame, so that "expressed in the reference frame"
        // is a different thing from "expressed in the world" and a gate can
        // tell them apart.
        const double angle = 0.37;
        reference_pose.R_PF << std::cos(angle), -std::sin(angle), 0.0,
            std::sin(angle), std::cos(angle), 0.0, 0.0, 0.0, 1.0;
        reference_pose.p_PoFo_P = Eigen::Vector3d(0.31, -0.17, 0.23);
        const auto reference_frame =
            model->AddFixedFrame("reference_attachment", first, reference_pose);
        orvd::multibody_runtime::FixedFramePoseParameters same_body_pose;
        same_body_pose.p_PoFo_P = Eigen::Vector3d(-0.09, 0.16, 0.28);
        const auto same_body_frame =
            model->AddFixedFrame("same_body_attachment", first, same_body_pose);

        orvd::multibody_runtime::FixedFramePoseParameters opposite_pose;
        opposite_pose.p_PoFo_P = Eigen::Vector3d(-0.41, 0.29, -0.13);
        const auto opposite_frame =
            model->AddFixedFrame("opposite_attachment", second, opposite_pose);

        model->DeclareFreeBody(first);
        model->DeclareFreeBody(second);
        model->Finalize();

        reference_end = ForceElementEnd{reference_frame};
        same_body_end = ForceElementEnd{same_body_frame};
        opposite_end = ForceElementEnd{opposite_frame};
        context = model->CreateDefaultContext();
        SetState();
    }

    // Positions the two bodies apart, with the reference body rotated, and gives
    // both bodies angular and translational velocity so that the relative
    // motion has content along every axis and the two ends' angular velocities
    // differ.
    void SetState(double velocity_sign = 1.0) const {
        Eigen::VectorXd positions(model->num_generalized_positions());
        Eigen::VectorXd velocities(model->num_generalized_velocities());
        const Eigen::Quaterniond first_orientation(
            Eigen::AngleAxisd(0.21, Eigen::Vector3d(0.3, 0.5, 0.81).normalized()));
        positions.segment<4>(0) << first_orientation.w(), first_orientation.x(),
            first_orientation.y(), first_orientation.z();
        positions.segment<3>(4) << 0.13, -0.07, 0.19;
        const Eigen::Quaterniond second_orientation(
            Eigen::AngleAxisd(-0.14, Eigen::Vector3d(0.7, -0.2, 0.6).normalized()));
        positions.segment<4>(7) << second_orientation.w(),
            second_orientation.x(), second_orientation.y(),
            second_orientation.z();
        positions.segment<3>(11) << 0.92, 0.44, -0.51;
        velocities.segment<3>(0) << 0.23, -0.41, 0.17;
        velocities.segment<3>(3) << 0.11, 0.29, -0.37;
        velocities.segment<3>(6) << -0.19, 0.33, 0.27;
        velocities.segment<3>(9) << 0.41, -0.23, 0.13;
        velocities *= velocity_sign;
        model->SetGeneralizedState(context.get(), positions, velocities);
    }
};

struct MotionSample {
    Eigen::Vector3d displacement_in_reference;
    Eigen::Vector3d velocity_in_reference;
    Eigen::Vector3d angular_velocity_in_reference;
    Eigen::Matrix3d rotation_of_opposite_in_reference;
    Eigen::Matrix3d rotation_of_reference_in_world;
    Eigen::Vector3d displacement_in_world;
    Eigen::Vector3d reference_point_in_world;
    Eigen::Vector3d opposite_point_in_world;
};

// The same relative motion the plan reads, recomputed here from the model's
// pose and velocity queries rather than from the plan's own arithmetic.
MotionSample SampleMotion(const TwoBodyFixture& fixture) {
    const auto& model = *fixture.model;
    const auto reference_pose =
        model.CalcPoseInWorld(*fixture.context, fixture.reference_end.frame);
    const auto opposite_pose =
        model.CalcPoseInWorld(*fixture.context, fixture.opposite_end.frame);
    const auto relative =
        model.CalcFrameSpatialVelocityRelativeToFrameExpressedInFrame(
            *fixture.context, fixture.opposite_end.frame,
            fixture.reference_end.frame, fixture.reference_end.frame);
    MotionSample sample;
    sample.reference_point_in_world = reference_pose.translation();
    sample.opposite_point_in_world = opposite_pose.translation();
    sample.displacement_in_world =
        opposite_pose.translation() - reference_pose.translation();
    sample.rotation_of_reference_in_world = reference_pose.rotation();
    sample.displacement_in_reference =
        reference_pose.rotation().transpose() * sample.displacement_in_world;
    sample.rotation_of_opposite_in_reference =
        reference_pose.rotation().transpose() * opposite_pose.rotation();
    sample.velocity_in_reference =
        relative.translational_velocity_at_frame_origin_meters_per_second();
    sample.angular_velocity_in_reference =
        relative.angular_velocity_radians_per_second();
    return sample;
}

Eigen::Vector3d PointVelocityInWorld(const TwoBodyFixture& fixture,
                                     const ForceElementEnd& end) {
    const auto velocity =
        fixture.model->CalcFrameSpatialVelocityRelativeToWorldExpressedInWorld(
            *fixture.context, end.frame);
    return velocity.translational_velocity_at_frame_origin_meters_per_second();
}

Eigen::Vector3d AngularVelocityInWorld(const TwoBodyFixture& fixture,
                                       const ForceElementEnd& end) {
    return fixture.model
        ->CalcFrameSpatialVelocityRelativeToWorldExpressedInWorld(
            *fixture.context, end.frame)
        .angular_velocity_radians_per_second();
}

// The power the two wrenches deliver to the two bodies, computed from the
// wrenches and the endpoint velocities and not from any constitutive law. This
// is what makes the energy statements below independent of the code they check.
double AppliedPower(const TwoBodyFixture& fixture,
                    const std::vector<AppliedBodyWrench>& wrenches) {
    const Eigen::Vector3d reference_velocity =
        PointVelocityInWorld(fixture, fixture.reference_end);
    const Eigen::Vector3d opposite_velocity =
        PointVelocityInWorld(fixture, fixture.opposite_end);
    const Eigen::Vector3d reference_angular =
        AngularVelocityInWorld(fixture, fixture.reference_end);
    const Eigen::Vector3d opposite_angular =
        AngularVelocityInWorld(fixture, fixture.opposite_end);
    return wrenches[0].force_newtons.dot(reference_velocity) +
           wrenches[0].torque_about_point_newton_metres.dot(reference_angular) +
           wrenches[1].force_newtons.dot(opposite_velocity) +
           wrenches[1].torque_about_point_newton_metres.dot(opposite_angular);
}

std::vector<AppliedBodyWrench> Evaluate(
    const TwoBodyFixture& fixture, const VehicleForcePlan& plan,
    const Eigen::VectorXd& series_forces, const Eigen::VectorXd& nominal_forces,
    Eigen::VectorXd& series_derivatives) {
    std::vector<AppliedBodyWrench> wrenches(
        static_cast<std::size_t>(plan.body_wrench_count()));
    plan.CalcAppliedForces(0.0, *fixture.context, series_forces, nominal_forces,
                           wrenches, series_derivatives);
    return wrenches;
}

VehicleForceElementCollection WithTranslationalElements(
    std::vector<TranslationalSpringDamper> elements) {
    VehicleForceElementCollection collection;
    collection.translational_spring_dampers = std::move(elements);
    return collection;
}

VehicleForceElementCollection WithRollElements(
    std::vector<RollSpringDamperCouple> elements) {
    VehicleForceElementCollection collection;
    collection.roll_spring_damper_couples = std::move(elements);
    return collection;
}

VehicleForceElementCollection WithSeriesElements(
    std::vector<SeriesSpringViscousDamper> elements) {
    VehicleForceElementCollection collection;
    collection.series_spring_viscous_dampers = std::move(elements);
    return collection;
}

VehicleForceElementCollection WithPointToPointSeriesElements(
    std::vector<PointToPointSeriesSpringBilinearDamper> elements) {
    VehicleForceElementCollection collection;
    collection.point_to_point_series_spring_bilinear_dampers =
        std::move(elements);
    return collection;
}

VehicleForceElementCollection WithPointToPointLinearElements(
    std::vector<PointToPointLinearSpringDamper> elements) {
    VehicleForceElementCollection collection;
    collection.point_to_point_linear_spring_dampers = std::move(elements);
    return collection;
}

VehicleForceElementCollection WithClippedElements(
    std::vector<SaturatedPiecewiseLinearDamper> elements) {
    VehicleForceElementCollection collection;
    collection.saturated_piecewise_linear_dampers = std::move(elements);
    return collection;
}

VehicleForceElementCollection WithBushingElements(
    std::vector<ReferenceFrameLinearBushing> elements) {
    VehicleForceElementCollection collection;
    collection.reference_frame_linear_bushings =
        std::move(elements);
    return collection;
}

// ---------------------------------------------------------------------------
// Gate 3 — the full wrench, and the endpoint power identity
// ---------------------------------------------------------------------------

void CheckFullWrenchAndPower() {
    const TwoBodyFixture fixture;
    const Eigen::Vector3d stiffness(31000.0, 17000.0, 23000.0);
    const Eigen::Vector3d damping(410.0, 230.0, 370.0);
    VehicleForcePlan plan(
        *fixture.model,
        WithTranslationalElements({TranslationalSpringDamper{
            "test_translation", fixture.reference_end, fixture.opposite_end,
            {stiffness, damping}}}));
    Eigen::VectorXd no_state(0);
    Eigen::VectorXd nominal(3);
    nominal << 1300.0, -900.0, 2100.0;
    Eigen::VectorXd derivatives(0);
    const auto wrenches =
        Evaluate(fixture, plan, no_state, nominal, derivatives);

    const MotionSample motion = SampleMotion(fixture);
    const Eigen::Vector3d force_in_reference =
        stiffness.cwiseProduct(motion.displacement_in_reference) +
        damping.cwiseProduct(motion.velocity_in_reference) + nominal;
    const Eigen::Vector3d force_in_world =
        motion.rotation_of_reference_in_world * force_in_reference;
    const Eigen::Vector3d support_moment =
        motion.displacement_in_world.cross(force_in_world);

    Expect(motion.displacement_in_world.norm() > 0.5,
           "the fixture's two ends are far apart, so the support moment is a "
           "real quantity rather than zero");
    Expect(std::abs(force_in_world.normalized().dot(
               motion.displacement_in_world.normalized())) < 0.99,
           "the constitutive force is not along the line joining the ends, "
           "which is what makes the support moment necessary");

    // The per-body wrench, componentwise against the analytic contract. This is
    // the assertion that survives every wrong emission below; the balance
    // identities on their own do not.
    Expect((wrenches[0].force_newtons - force_in_world).cwiseAbs().maxCoeff() <=
               1.0e-9 * force_in_world.cwiseAbs().maxCoeff(),
           "the reference end receives the constitutive force");
    Expect((wrenches[0].torque_about_point_newton_metres - support_moment)
                   .cwiseAbs()
                   .maxCoeff() <= 1.0e-9 * support_moment.cwiseAbs().maxCoeff(),
           "the reference end receives the support moment (opposite point minus "
           "reference point) crossed with that force");
    Expect((wrenches[1].force_newtons + force_in_world).cwiseAbs().maxCoeff() <=
               1.0e-9 * force_in_world.cwiseAbs().maxCoeff(),
           "the opposite end receives the equal and opposite force");
    Expect(wrenches[1].torque_about_point_newton_metres ==
               Eigen::Vector3d::Zero(),
           "the opposite end receives no free moment");
    const auto reference_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.reference_end.frame).value();
    const auto opposite_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.opposite_end.frame).value();
    Expect(wrenches[0].body == reference_point.body &&
               wrenches[1].body == opposite_point.body &&
               wrenches[0].point_position_in_body_frame_meters ==
                   reference_point.position_in_body_frame_meters &&
               wrenches[1].point_position_in_body_frame_meters ==
                   opposite_point.position_in_body_frame_meters,
           "each wrench lands on the body and at the point its end names");

    // Balance about an arbitrary origin.
    const Eigen::Vector3d moment_centre(0.83, -1.27, 0.44);
    const Eigen::Vector3d total_force =
        wrenches[0].force_newtons + wrenches[1].force_newtons;
    const Eigen::Vector3d total_moment =
        wrenches[0].torque_about_point_newton_metres +
        wrenches[1].torque_about_point_newton_metres +
        (motion.reference_point_in_world - moment_centre)
            .cross(wrenches[0].force_newtons) +
        (motion.opposite_point_in_world - moment_centre)
            .cross(wrenches[1].force_newtons);
    const double scale = force_in_world.norm() *
                         std::max(1.0, motion.displacement_in_world.norm());
    Expect(total_force.cwiseAbs().maxCoeff() <= 1.0e-9 * force_in_world.norm(),
           "the pair exerts no net force");
    Expect(total_moment.cwiseAbs().maxCoeff() <= 1.0e-9 * scale,
           "the pair exerts no net moment about an arbitrary point");

    // What each wrong way of emitting the pair would give. Stating them here
    // rather than only mutating the library keeps the reason each is wrong in
    // the same place as the contract, and shows what each identity can and
    // cannot see.
    const Eigen::Vector3d moment_without_support =
        total_moment - wrenches[0].torque_about_point_newton_metres;
    Expect(moment_without_support.cwiseAbs().maxCoeff() > 1.0e-3 * scale,
           "omitting the support moment leaves a net moment the balance above "
           "would catch");
    // Both forces moved to the midpoint: still balanced, for any moment centre,
    // because a pair of equal and opposite forces at one point always is. Only
    // the per-body assertion and the power identity see this one.
    // Moving both forces to their midpoint would remain balanced by algebra;
    // the product-independent balance above therefore cannot distinguish that
    // wrong implementation. The endpoint-power check below can.

    // The endpoint power identity, which does see the midpoint variant.
    const double applied_power = AppliedPower(fixture, wrenches);
    const double constitutive_power =
        -force_in_reference.dot(motion.velocity_in_reference);
    Expect(std::abs(applied_power - constitutive_power) <=
               1.0e-9 * std::abs(constitutive_power),
           "the power the two wrenches deliver equals the constitutive power, "
           "computed from the wrenches and the endpoint velocities rather than "
           "from the force law");
    const Eigen::Vector3d reference_angular =
        AngularVelocityInWorld(fixture, fixture.reference_end);
    const Eigen::Vector3d opposite_angular =
        AngularVelocityInWorld(fixture, fixture.opposite_end);
    const double midpoint_power_error =
        force_in_world.dot(
            0.5 * (PointVelocityInWorld(fixture, fixture.reference_end) -
                   PointVelocityInWorld(fixture, fixture.opposite_end))) -
        constitutive_power;
    Expect(std::abs(midpoint_power_error) > 1.0e-3 * std::abs(constitutive_power),
           "and it separates the midpoint variant, whose endpoint power differs "
           "measurably");
    Expect((reference_angular - opposite_angular).cwiseAbs().maxCoeff() > 0.1,
           "the two ends turn at different rates, which is the condition under "
           "which the power identity can see a misplaced application point");
}

void CheckReferenceFrameBushing() {
    const TwoBodyFixture fixture;
    const Eigen::Vector3d stiffness(31000.0, 17000.0, 23000.0);
    const Eigen::Vector3d damping(410.0, 230.0, 370.0);
    const Eigen::Vector3d rotational_damping(170.0, 290.0, 430.0);
    const VehicleForcePlan plan(
        *fixture.model,
        WithBushingElements({ReferenceFrameLinearBushing{
            "test_bushing", fixture.reference_end, fixture.opposite_end,
            {stiffness, damping, rotational_damping}}}));
    Eigen::VectorXd no_state(0);
    Eigen::VectorXd no_nominal(0);
    Eigen::VectorXd derivatives(0);
    const auto wrenches =
        Evaluate(fixture, plan, no_state, no_nominal, derivatives);
    const MotionSample motion = SampleMotion(fixture);

    // Reconstruct the rotating-frame derivative from absolute endpoint motion.
    const Eigen::Vector3d reference_angular =
        AngularVelocityInWorld(fixture, fixture.reference_end);
    const Eigen::Vector3d opposite_angular =
        AngularVelocityInWorld(fixture, fixture.opposite_end);
    const Eigen::Vector3d relative_velocity =
        motion.rotation_of_reference_in_world.transpose() *
        (PointVelocityInWorld(fixture, fixture.opposite_end) -
         PointVelocityInWorld(fixture, fixture.reference_end) -
         reference_angular.cross(motion.displacement_in_world));
    const Eigen::Vector3d relative_angular =
        motion.rotation_of_reference_in_world.transpose() *
        (opposite_angular - reference_angular);
    const Eigen::Vector3d force_in_reference =
        stiffness.cwiseProduct(motion.displacement_in_reference) +
        damping.cwiseProduct(relative_velocity);
    const Eigen::Vector3d moment_in_reference =
        rotational_damping.cwiseProduct(relative_angular);
    const Eigen::Vector3d force_in_world =
        motion.rotation_of_reference_in_world * force_in_reference;
    const Eigen::Vector3d moment_in_world =
        motion.rotation_of_reference_in_world * moment_in_reference;
    const Eigen::Vector3d support_moment =
        motion.displacement_in_world.cross(force_in_world);
    const double force_scale = force_in_world.norm();
    const double moment_scale = support_moment.norm() + moment_in_world.norm();

    Expect(plan.reference_frame_linear_bushing_count() == 1 &&
               plan.body_wrench_count() == 2 &&
               plan.series_spring_damper_force_state_count() == 0 &&
               plan.nominal_force_component_count() == 0,
           "the reference-frame bushing has two wrenches and no state or "
           "nominal-force slot");
    Expect(support_moment.norm() > 1.0 && moment_in_world.norm() > 1.0 &&
               reference_angular.cross(motion.displacement_in_world).norm() >
                   0.01,
           "bushing checks exercise noncentral force, rotational damping and "
           "a rotating reference frame");
    Expect((wrenches[0].force_newtons - force_in_world).norm() <=
               1.0e-9 * force_scale &&
               (wrenches[1].force_newtons + force_in_world).norm() <=
                   1.0e-9 * force_scale,
           "bushing force follows the three reference-frame coefficients");
    Expect((wrenches[0].torque_about_point_newton_metres - support_moment -
            moment_in_world).norm() <= 1.0e-9 * moment_scale &&
               (wrenches[1].torque_about_point_newton_metres + moment_in_world)
                       .norm() <= 1.0e-9 * moment_scale,
           "only the reference end carries support torque; rotational damping "
           "uses physical angular velocity and opposite pure moments");
    const auto reference_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.reference_end.frame).value();
    const auto opposite_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.opposite_end.frame).value();
    Expect(wrenches[0].body == reference_point.body &&
               wrenches[1].body == opposite_point.body &&
               wrenches[0].point_position_in_body_frame_meters ==
                   reference_point.position_in_body_frame_meters &&
               wrenches[1].point_position_in_body_frame_meters ==
                   opposite_point.position_in_body_frame_meters &&
               wrenches[0].expressed_in_frame == fixture.model->world_frame() &&
               wrenches[1].expressed_in_frame == fixture.model->world_frame(),
           "bushing forces act at the actual attachment points in world axes");

    const Eigen::Vector3d origin(0.83, -1.27, 0.44);
    const Eigen::Vector3d total_moment =
        wrenches[0].torque_about_point_newton_metres +
        wrenches[1].torque_about_point_newton_metres +
        (motion.reference_point_in_world - origin)
            .cross(wrenches[0].force_newtons) +
        (motion.opposite_point_in_world - origin)
            .cross(wrenches[1].force_newtons);
    Expect((wrenches[0].force_newtons + wrenches[1].force_newtons).norm() <=
               1.0e-9 * force_scale &&
               total_moment.norm() <= 1.0e-9 * moment_scale,
           "bushing wrenches balance about an arbitrary point");
    const double stored_energy_rate =
        stiffness.cwiseProduct(motion.displacement_in_reference)
            .dot(relative_velocity);
    const double dissipated_power =
        damping.cwiseProduct(relative_velocity).dot(relative_velocity) +
        rotational_damping.cwiseProduct(relative_angular).dot(relative_angular);
    const double power = AppliedPower(fixture, wrenches);
    Expect(std::abs(power + stored_energy_rate + dissipated_power) <=
               1.0e-9 * (std::abs(power) + std::abs(stored_energy_rate) +
                         dissipated_power),
           "endpoint power equals spring energy change and translational plus "
           "physical-angular-velocity dissipation");
}

// ---------------------------------------------------------------------------
// Gate 4 — storage and dissipation, family by family
// ---------------------------------------------------------------------------

void CheckTranslationalEnergyIdentity() {
    const TwoBodyFixture fixture;
    const Eigen::Vector3d stiffness(31000.0, 17000.0, 23000.0);
    const Eigen::Vector3d damping(410.0, 230.0, 370.0);
    VehicleForcePlan plan(
        *fixture.model,
        WithTranslationalElements({TranslationalSpringDamper{
            "test_translation", fixture.reference_end, fixture.opposite_end,
            {stiffness, damping}}}));
    Eigen::VectorXd no_state(0);
    Eigen::VectorXd nominal(3);
    nominal << 1300.0, -900.0, 2100.0;
    Eigen::VectorXd derivatives(0);
    const auto wrenches =
        Evaluate(fixture, plan, no_state, nominal, derivatives);
    const MotionSample motion = SampleMotion(fixture);

    // With a preload the potential is affine, not quadratic:
    //   U = 1/2 d' K d + F_nominal . d
    // and its rate is (K d + F_nominal) . d_dot. The damper dissipates
    //   D = d_dot' C d_dot >= 0.
    const double potential_rate =
        (stiffness.cwiseProduct(motion.displacement_in_reference) + nominal)
            .dot(motion.velocity_in_reference);
    const double dissipation = motion.velocity_in_reference.dot(
        damping.cwiseProduct(motion.velocity_in_reference));
    const double absorbed = -AppliedPower(fixture, wrenches);
    const double scale =
        std::max({1.0, std::abs(potential_rate), std::abs(dissipation)});
    Expect(std::abs(absorbed - (potential_rate + dissipation)) <=
               512.0 * kMachine * scale,
           "an algebraic translational spring-damper absorbs exactly the rate "
           "of its affine potential plus its dissipation");
    Expect(dissipation > 0.0, "and its dissipation is positive on this fixture");
    Expect(std::abs(nominal.dot(motion.velocity_in_reference)) >
               1.0e-3 * std::abs(potential_rate),
           "the preload contributes measurably to the potential rate, so the "
           "affine term is exercised rather than assumed");
}

void CheckSeriesEnergyIdentity() {
    const TwoBodyFixture fixture;
    constexpr double kStiffness = 4.0e5;
    constexpr double kDamping = 9.0e3;
    VehicleForcePlan plan(
        *fixture.model,
        WithSeriesElements({SeriesSpringViscousDamper{
            "test_series", fixture.reference_end, fixture.opposite_end,
            ForceElementAxis::kLateral, {kStiffness, kDamping}}}));
    Eigen::VectorXd series(1);
    series << 3700.0;
    Eigen::VectorXd nominal(0);
    Eigen::VectorXd derivatives(1);
    const auto wrenches = Evaluate(fixture, plan, series, nominal, derivatives);

    // The spring stores F^2 / (2 K) and the damper dissipates F^2 / C.
    const double force = series[0];
    const double stored_rate = force * derivatives[0] / kStiffness;
    const double dissipation = force * force / kDamping;
    const double absorbed = -AppliedPower(fixture, wrenches);
    const double scale =
        std::max({1.0, std::abs(stored_rate), std::abs(dissipation)});
    Expect(std::abs(absorbed - (stored_rate + dissipation)) <=
               512.0 * kMachine * scale,
           "a series spring-viscous damper absorbs the rate of its stored "
           "energy plus its dissipation");
    Expect(std::abs(stored_rate) > 1.0 && dissipation > 1.0,
           "both terms are far from zero on this fixture");
}

void CheckClippedDamperLawAndDissipation() {
    const TwoBodyFixture fixture;
    SaturatedPiecewiseLinearDamper damper{
        "test_clipped", fixture.reference_end, fixture.opposite_end,
        ForceElementAxis::kLongitudinal,
        {{SaturatedPiecewiseLinearDamperPoint{0.0, 0.0},
          SaturatedPiecewiseLinearDamperPoint{0.02, 12000.0},
          SaturatedPiecewiseLinearDamperPoint{0.04, 12000.0}}}};

    // Continuity at the origin, on the linear run, at the saturation corner and
    // inside both saturated regions; and odd symmetry everywhere.
    Expect(VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(damper, 0.0) ==
               0.0,
           "the clipped law passes through the origin");
    Expect(std::abs(VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(
                        damper, 0.01) -
                    6000.0) <= 1.0e-9,
           "it interpolates linearly inside the first segment");
    Expect(std::abs(VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(
                        damper, 0.02) -
                    12000.0) <= 1.0e-9,
           "it reaches the stated force at the saturation corner");
    for (const double speed : {0.041, 0.5, 12.0}) {
        Expect(VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(damper,
                                                                    speed) ==
                   12000.0,
               "beyond the last breakpoint it holds rather than extrapolating");
    }
    double worst_odd_residual = 0.0;
    double worst_continuity_jump = 0.0;
    double previous =
        VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(damper, -0.06);
    for (int step = -600; step <= 600; ++step) {
        const double speed = 1.0e-4 * static_cast<double>(step);
        const double force =
            VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(damper, speed);
        const double mirrored =
            VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(damper, -speed);
        worst_odd_residual = std::max(worst_odd_residual, std::abs(force + mirrored));
        worst_continuity_jump =
            std::max(worst_continuity_jump, std::abs(force - previous));
        previous = force;
        Expect(force * speed >= 0.0,
               "the clipped damper never returns power at any sampled speed");
    }
    Expect(worst_odd_residual <= 1.0e-9,
           "the law is odd, because only its non-negative half is written down");
    // One step of 1e-4 m/s on the steepest segment moves the force by
    // 600000 * 1e-4 = 60 N; anything much larger would be a jump.
    Expect(worst_continuity_jump <= 61.0,
           "the law is continuous: no sampled step jumps by more than the "
           "steepest segment's slope allows");

    VehicleForcePlan plan(
        *fixture.model,
        WithClippedElements({damper}));
    Eigen::VectorXd none(0);
    Eigen::VectorXd derivatives(0);
    const auto wrenches = Evaluate(fixture, plan, none, none, derivatives);
    const double absorbed = -AppliedPower(fixture, wrenches);
    Expect(absorbed >= 0.0,
           "a damper with no storage absorbs non-negative power");
    Expect(absorbed > 1.0,
           "and it absorbs measurably on this fixture, so the sign statement is "
           "not a comparison of two zeros");
}

void CheckRollCoupleAndItsFiniteAttitudeResidual() {
    const TwoBodyFixture fixture;
    constexpr double kStiffness = 1.5e6;
    constexpr double kDamping = 2.5e2;
    VehicleForcePlan plan(
        *fixture.model,
        WithRollElements({RollSpringDamperCouple{
            "test_roll", fixture.reference_end, fixture.opposite_end,
            {kStiffness, kDamping}}}));
    Eigen::VectorXd none(0);
    Eigen::VectorXd derivatives(0);
    const auto wrenches = Evaluate(fixture, plan, none, none, derivatives);
    const MotionSample motion = SampleMotion(fixture);

    // A pure couple: no force at all, and equal and opposite moments.
    Expect(wrenches[0].force_newtons == Eigen::Vector3d::Zero() &&
               wrenches[1].force_newtons == Eigen::Vector3d::Zero(),
           "a roll couple exerts no translational force");
    Expect((wrenches[0].torque_about_point_newton_metres +
            wrenches[1].torque_about_point_newton_metres)
                   .cwiseAbs()
                   .maxCoeff() <= 1.0e-9,
           "its two moments are equal and opposite");

    // The moment is about the reference frame's own first axis and nothing
    // else. An implementation that mapped it through an attitude Jacobian would
    // put components on the other two axes.
    const Eigen::Vector3d moment_in_reference =
        motion.rotation_of_reference_in_world.transpose() *
        wrenches[0].torque_about_point_newton_metres;
    Expect(std::abs(moment_in_reference.y()) <=
                   1.0e-9 * std::abs(moment_in_reference.x()) &&
               std::abs(moment_in_reference.z()) <=
                   1.0e-9 * std::abs(moment_in_reference.x()),
           "the moment lies on the reference frame's first axis alone, which a "
           "generalized-force map through Euler angles would not give");

    const double roll = motion.rotation_of_opposite_in_reference(2, 1);
    const double roll_rate = motion.angular_velocity_in_reference.x();
    Expect(std::abs(roll) > 1.0e-3,
           "the fixture is at a finite roll, so the linearisation residual "
           "below is a real quantity");

    // The geometric rate of the roll coordinate is the exact derivative of that
    // matrix entry, which is not the same as the angular velocity's first
    // component once the attitude is finite:
    //   d/dt R(2,1) = [ -omega x R ](2,1)  for R the rotation of the opposite
    // frame in the reference frame, with omega the relative angular velocity in
    // the reference frame.
    const Eigen::Matrix3d& rotation = motion.rotation_of_opposite_in_reference;
    const Eigen::Vector3d omega = motion.angular_velocity_in_reference;
    Eigen::Matrix3d skew;
    skew << 0.0, -omega.z(), omega.y(), omega.z(), 0.0, -omega.x(), -omega.y(),
        omega.x(), 0.0;
    const double geometric_roll_rate = (skew * rotation)(2, 1);

    const double potential_rate = kStiffness * roll * geometric_roll_rate;
    const double dissipation = kDamping * roll_rate * roll_rate;
    const double residual =
        kStiffness * roll * (roll_rate - geometric_roll_rate);
    const double absorbed = -AppliedPower(fixture, wrenches);
    const double scale = std::max({1.0, std::abs(potential_rate),
                                   std::abs(dissipation), std::abs(residual)});
    Expect(std::abs(absorbed - (potential_rate + dissipation + residual)) <=
               512.0 * kMachine * scale,
           "the roll couple absorbs the potential rate plus the dissipation "
           "plus the finite-attitude linearisation residual, rebuilt as its own "
           "term");
    Expect(std::abs(residual) > 1.0e-4 * std::abs(potential_rate),
           "that residual is measurable at this attitude rather than being "
           "absorbed into a tolerance; the fixture carries relative yaw and "
           "pitch rate, without which its leading term would vanish");
}

// ---------------------------------------------------------------------------
// Gate 1 — the analytic oracle for the series law
// ---------------------------------------------------------------------------

void CheckSeriesAnalyticDerivative() {
    // The full time-domain analytic response is checked through the real
    // VehicleForcePlan -> SystemRhsBridge -> CVODE chain in the integrator
    // gate.  This family-level gate keeps only the independent one-step law.
    constexpr double kStiffness = 2000.0;
    constexpr double kDamping = 500.0;
    const TwoBodyFixture fixture;
    VehicleForcePlan plan(
        *fixture.model,
        WithSeriesElements({SeriesSpringViscousDamper{
            "test_series", fixture.reference_end, fixture.opposite_end,
            ForceElementAxis::kLateral, {kStiffness, kDamping}}}));
    Eigen::VectorXd series(1);
    series << 640.0;
    Eigen::VectorXd nominal(0);
    Eigen::VectorXd derivatives(1);
    (void)Evaluate(fixture, plan, series, nominal, derivatives);
    const MotionSample motion = SampleMotion(fixture);
    const double expected_rate =
        kStiffness * motion.velocity_in_reference.y() -
        (kStiffness / kDamping) * series[0];
    Expect(std::abs(derivatives[0] - expected_rate) <=
               1.0e-9 * std::abs(expected_rate),
           "the plan produces the same state derivative the law states, along "
           "the axis the element names");
    Expect(std::abs(motion.velocity_in_reference.y()) > 1.0e-3,
           "the fixture's relative velocity along that axis is non-zero, so the "
           "velocity term is exercised");
}

void CheckPointToPointSeriesLawAndWrenches() {
    const TwoBodyFixture fixture;
    constexpr double kStiffness = 2000.0;
    PointToPointSeriesSpringBilinearDamper element{
        "point_to_point_series", fixture.reference_end, fixture.opposite_end,
        {kStiffness, 500.0, 100.0, 125.0}};
    VehicleForcePlan plan(*fixture.model,
                         WithPointToPointSeriesElements({element}));
    Expect(plan.series_spring_damper_force_state_count() == 1 &&
               plan.point_to_point_series_spring_bilinear_damper_count() == 1 &&
               plan.body_wrench_count() == 2,
           "one point-to-point series element owns one force state and two wrenches");
    const MotionSample motion = SampleMotion(fixture);
    const Eigen::Vector3d direction = motion.displacement_in_world.normalized();
    const double length_rate =
        direction.dot(PointVelocityInWorld(fixture, fixture.opposite_end) -
                      PointVelocityInWorld(fixture, fixture.reference_end));
    Expect(std::abs(length_rate) > 1.0e-3,
           "the rotating attachment fixture has a nonzero length rate");
    const auto reference_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.reference_end.frame).value();
    const auto opposite_point = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.opposite_end.frame).value();
    const Eigen::Vector3d moment_centre(0.83, -1.27, 0.44);
    Eigen::VectorXd state(1);
    Eigen::VectorXd derivative(1);
    const Eigen::VectorXd nominal(0);
    // These independently tabulated inverse values include both knees and
    // outer-branch speeds beyond the nominal curve table's range.
    const std::vector<std::pair<double, double>> force_and_damper_speed{
        {-350.0, -2.2}, {-100.0, -0.2}, {-40.0, -0.08}, {0.0, 0.0},
        {40.0, 0.08}, {100.0, 0.2}, {350.0, 2.2}};
    for (const auto& [force, damper_speed] : force_and_damper_speed) {
        state[0] = force;
        const auto wrenches = Evaluate(fixture, plan, state, nominal, derivative);
        const double expected_rate = kStiffness * (length_rate - damper_speed);
        Expect(std::abs(derivative[0] - expected_rate) <=
                   512.0 * kMachine * std::max(1.0, std::abs(expected_rate)),
               "bilinear inversion gives the signed inner, knee and outer rates");
        const double force_scale = std::max(1.0, std::abs(force));
        Expect((wrenches[0].force_newtons - force * direction).norm() <=
                       64.0 * kMachine * force_scale &&
                   wrenches[1].force_newtons == -wrenches[0].force_newtons,
               "positive force pulls the actual endpoints together");
        Expect(wrenches[0].torque_about_point_newton_metres.isZero(0.0) &&
                   wrenches[1].torque_about_point_newton_metres.isZero(0.0),
               "a central point-to-point force adds no endpoint couple");
        Expect(wrenches[0].body == reference_point.body &&
                   wrenches[1].body == opposite_point.body &&
                   wrenches[0].point_position_in_body_frame_meters ==
                       reference_point.position_in_body_frame_meters &&
                   wrenches[1].point_position_in_body_frame_meters ==
                       opposite_point.position_in_body_frame_meters,
               "both forces act at their declared attachment points");
        const Eigen::Vector3d net_moment =
            (motion.reference_point_in_world - moment_centre)
                .cross(wrenches[0].force_newtons) +
            (motion.opposite_point_in_world - moment_centre)
                .cross(wrenches[1].force_newtons);
        Expect(net_moment.norm() <= 512.0 * kMachine * force_scale,
               "the endpoint pair balances moment about an arbitrary point");
        const double stored_rate = force * derivative[0] / kStiffness;
        const double dissipation = force * damper_speed;
        const double power = AppliedPower(fixture, wrenches);
        const double power_scale = std::max(
            {1.0, std::abs(stored_rate), std::abs(dissipation), std::abs(power)});
        Expect(std::abs(power + force * length_rate) <=
                       512.0 * kMachine * power_scale &&
                   std::abs(power + stored_rate + dissipation) <=
                       512.0 * kMachine * power_scale &&
                   dissipation >= 0.0,
               "endpoint power equals minus spring storage rate and dissipation");
    }

    element.parameters.damping_above_knee_newton_seconds_per_meter =
        element.parameters.damping_below_knee_newton_seconds_per_meter;
    VehicleForcePlan linear_plan(*fixture.model,
                                 WithPointToPointSeriesElements({element}));
    for (const double force : {-350.0, 40.0, 350.0}) {
        state[0] = force;
        (void)Evaluate(fixture, linear_plan, state, nominal, derivative);
        const double expected_rate = kStiffness * (length_rate - force / 500.0);
        Expect(std::abs(derivative[0] - expected_rate) <=
                   512.0 * kMachine * std::max(1.0, std::abs(expected_rate)),
               "equal damping slopes reduce to the linear constitutive law");
    }
}

void CheckPointToPointLinearLawAndWrenches() {
    const TwoBodyFixture fixture;
    constexpr double stiffness = 8000.0;
    constexpr double damping = 130.0;
    const Eigen::VectorXd empty(0);
    Eigen::VectorXd no_derivative(0);
    for (const double velocity_sign : {-1.0, 1.0}) {
        fixture.SetState(velocity_sign);
        const MotionSample motion = SampleMotion(fixture);
        const double length = motion.displacement_in_world.stableNorm();
        const Eigen::Vector3d direction = motion.displacement_in_world / length;
        const double rate = direction.dot(PointVelocityInWorld(fixture, fixture.opposite_end) -
                                          PointVelocityInWorld(fixture, fixture.reference_end));
        for (const double extension : {-0.15, 0.0, 0.15}) {
            const PointToPointLinearSpringDamper element{"coupler",
                                                         fixture.reference_end,
                                                         fixture.opposite_end,
                                                         {length - extension, stiffness, damping}};
            const VehicleForcePlan plan(*fixture.model, WithPointToPointLinearElements({element}));
            Expect(plan.point_to_point_linear_spring_damper_count() == 1 &&
                       plan.point_to_point_linear_spring_damper_name(0) == "coupler" &&
                       plan.series_spring_damper_force_state_count() == 0 &&
                       plan.nominal_force_component_count() == 0 && plan.body_wrench_count() == 2,
                   "point-to-point parallel law owns two wrenches and no state");
            const auto wrenches = Evaluate(fixture, plan, empty, empty, no_derivative);
            std::vector<PointToPointLinearSpringDamperObservation> observations(1);
            plan.CalcPointToPointLinearSpringDamperObservations(*fixture.context, observations);
            const double spring = stiffness * (length - element.parameters.nominal_length_meters);
            const double viscous = damping * rate;
            const double force = spring + viscous;
            const double scale =
                std::max({1.0, std::abs(force), std::abs(spring), std::abs(viscous)});
            const auto& observed = observations[0];
            Expect(
                std::abs(observed.length_meters - length) <= 16.0 * kMachine &&
                    std::abs(observed.length_rate_meters_per_second - rate) <= 64.0 * kMachine &&
                    std::abs(observed.spring_force_newtons - spring) <= 64.0 * kMachine * scale &&
                    std::abs(observed.damping_force_newtons - viscous) <= 64.0 * kMachine * scale &&
                    std::abs(observed.force_newtons - force) <= 128.0 * kMachine * scale,
                "observed parallel force uses actual endpoint distance and absolute velocities");
            Expect((wrenches[0].force_newtons - force * direction).norm() <=
                           128.0 * kMachine * scale &&
                       wrenches[1].force_newtons == -wrenches[0].force_newtons &&
                       wrenches[0].torque_about_point_newton_metres.isZero(0.0) &&
                       wrenches[1].torque_about_point_newton_metres.isZero(0.0),
                   "parallel law applies tensile or compressive central forces without couples");
            const auto reference = fixture.model->CalcFrameOriginAsBodyFixedPoint(
                *fixture.context, fixture.reference_end.frame).value();
            const auto opposite = fixture.model->CalcFrameOriginAsBodyFixedPoint(
                *fixture.context, fixture.opposite_end.frame).value();
            Expect(wrenches[0].body == reference.body && wrenches[1].body == opposite.body &&
                       wrenches[0].point_position_in_body_frame_meters ==
                           reference.position_in_body_frame_meters &&
                       wrenches[1].point_position_in_body_frame_meters ==
                           opposite.position_in_body_frame_meters,
                   "parallel forces retain both offset attachment points");
            const Eigen::Vector3d centre(0.83, -1.27, 0.44);
            const Eigen::Vector3d net_moment =
                (motion.reference_point_in_world - centre).cross(wrenches[0].force_newtons) +
                (motion.opposite_point_in_world - centre).cross(wrenches[1].force_newtons);
            Expect(net_moment.norm() <= 512.0 * kMachine * scale,
                   "parallel point forces balance moment about an arbitrary point");
            const double power = AppliedPower(fixture, wrenches);
            const double stored_rate = spring * rate;
            const double dissipation = damping * rate * rate;
            Expect(std::abs(power + stored_rate + dissipation) <= 512.0 * kMachine * scale,
                   "parallel endpoint power balances spring energy and nonnegative dissipation");
        }
    }
}

void CheckPointToPointHystereticLawAndWrenches() {
    const TwoBodyFixture fixture;
    constexpr double stiffness = 8000.0;
    constexpr double transition_speed = 0.001;
    const MotionSample motion = SampleMotion(fixture);
    const double length = motion.displacement_in_world.stableNorm();
    const Eigen::Vector3d direction = motion.displacement_in_world / length;
    const double base_rate = direction.dot(PointVelocityInWorld(fixture, fixture.opposite_end) -
                                           PointVelocityInWorld(fixture, fixture.reference_end));
    const Eigen::VectorXd empty(0);
    Eigen::VectorXd no_derivative(0);
    // A nominal force moves the length at which the law is zero, and changes nothing else.
    const std::pair<double, double> extensions_and_nominal_forces[]{
        {-0.15, 0.0}, {0.0, 0.0}, {0.15, 0.0}, {0.0, 700.0}, {0.05, -1100.0}, {-0.15, 500.0}};
    for (const double ratio : {0.0, 0.25, 1.0}) {
        for (const auto& [stated_extension, nominal_force] : extensions_and_nominal_forces) {
            const double extension = stated_extension + nominal_force / stiffness;
            for (const double fraction : {-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0}) {
                const double rate = fraction * transition_speed;
                fixture.SetState(rate / base_rate);
                VehicleForceElementCollection elements;
                elements.point_to_point_hysteretic_springs.push_back(
                    {"hysteretic", fixture.reference_end, fixture.opposite_end,
                     {length - stated_extension, stiffness, ratio, transition_speed}});
                const VehicleForcePlan plan(*fixture.model, std::move(elements));
                Expect(plan.point_to_point_hysteretic_spring_count() == 1 &&
                           plan.point_to_point_hysteretic_spring_name(0) == "hysteretic" &&
                           plan.series_spring_damper_force_state_count() == 0 &&
                           plan.nominal_force_component_count() == 1 &&
                           plan.body_wrench_count() == 2,
                       "hysteretic spring has two wrenches, one nominal force and no state");
                const Eigen::VectorXd nominal = Eigen::VectorXd::Constant(1, nominal_force);
                const auto wrenches = Evaluate(fixture, plan, empty, nominal, no_derivative);
                std::vector<PointToPointHystereticSpringObservation> observations(1);
                plan.CalcPointToPointHystereticSpringObservations(*fixture.context, nominal,
                                                                  observations);
                const double upper = stiffness * (extension + ratio * std::abs(extension));
                const double lower = stiffness * (extension - ratio * std::abs(extension));
                const double upper_weight = fraction <= -1.0  ? 0.0
                                            : fraction >= 1.0 ? 1.0
                                                              : (fraction + 1.0) / 2.0;
                const double expected = upper_weight * upper + (1.0 - upper_weight) * lower;
                const double spring = stiffness * extension;
                const double scale = std::max({1.0, std::abs(upper), std::abs(lower)});
                const auto& observed = observations[0];
                Expect(std::abs(observed.length_meters - length) <= 16.0 * kMachine &&
                           std::abs(observed.length_rate_meters_per_second - rate) <=
                               64.0 * kMachine &&
                           std::abs(observed.spring_force_newtons - spring) <=
                               128.0 * kMachine * scale &&
                           std::abs(observed.hysteresis_force_newtons - (expected - spring)) <=
                               256.0 * kMachine * scale &&
                           std::abs(observed.force_newtons - expected) <= 256.0 * kMachine * scale,
                       "hysteretic force interpolates the two envelopes on either side of zero");
                Expect((wrenches[0].force_newtons - expected * direction).norm() <=
                               256.0 * kMachine * scale &&
                           wrenches[1].force_newtons == -wrenches[0].force_newtons &&
                           wrenches[0].torque_about_point_newton_metres.isZero(0.0) &&
                           wrenches[1].torque_about_point_newton_metres.isZero(0.0),
                       "hysteretic spring emits central tensile and compressive forces");
                const auto reference = fixture.model->CalcFrameOriginAsBodyFixedPoint(
                    *fixture.context, fixture.reference_end.frame).value();
                const auto opposite = fixture.model->CalcFrameOriginAsBodyFixedPoint(
                    *fixture.context, fixture.opposite_end.frame).value();
                Expect(wrenches[0].body == reference.body && wrenches[1].body == opposite.body &&
                           wrenches[0].point_position_in_body_frame_meters ==
                               reference.position_in_body_frame_meters &&
                           wrenches[1].point_position_in_body_frame_meters ==
                               opposite.position_in_body_frame_meters,
                       "hysteretic forces act at the offset attachment points");
                const Eigen::Vector3d origin(0.83, -1.27, 0.44);
                const Eigen::Vector3d moment =
                    (motion.reference_point_in_world - origin).cross(wrenches[0].force_newtons) +
                    (motion.opposite_point_in_world - origin).cross(wrenches[1].force_newtons);
                const double dissipated_power = (expected - spring) * rate;
                Expect(moment.norm() <= 512.0 * kMachine * scale && dissipated_power >= 0.0 &&
                           std::abs(AppliedPower(fixture, wrenches) + spring * rate +
                                    dissipated_power) <= 512.0 * kMachine * scale,
                       "hysteretic endpoint power balances storage and non-negative dissipation");
            }
        }
    }
    const PointToPointHystereticSpring valid{
        "hysteretic", fixture.reference_end, fixture.opposite_end, {0.8, 8000.0, 0.25, 0.001}};
    const auto rejected = [&](const PointToPointHystereticSpring& element) {
        VehicleForceElementCollection elements;
        elements.point_to_point_hysteretic_springs.push_back(element);
        try {
            const VehicleForcePlan plan(*fixture.model, std::move(elements));
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    using Parameters = orvd::forces::PointToPointHystereticSpringParameters;
    for (const auto member :
         {&Parameters::nominal_length_meters, &Parameters::stiffness_newtons_per_meter,
          &Parameters::hysteresis_ratio,
          &Parameters::hysteresis_transition_speed_meters_per_second}) {
        for (const double value : {-1.0, std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::quiet_NaN()}) {
            auto invalid = valid;
            invalid.parameters.*member = value;
            Expect(rejected(invalid), "hysteretic spring rejects negative or nonfinite parameters");
        }
    }
    auto invalid = valid;
    invalid.parameters.hysteresis_ratio = 1.01;
    Expect(rejected(invalid), "hysteretic ratio must not exceed one");
    invalid = valid;
    invalid.parameters.hysteresis_transition_speed_meters_per_second = 0.0;
    Expect(rejected(invalid), "hysteretic transition speed is positive");
    invalid = valid;
    invalid.parameters.nominal_length_meters = 0.0;
    Expect(rejected(invalid), "hysteretic nominal length is positive");
    auto same_body = valid;
    same_body.opposite_end = fixture.same_body_end;
    Expect(!rejected(same_body), "hysteretic spring accepts different frames on one body");
}

void CheckTimeFunctions() {
    using namespace orvd::forces;
    std::vector<double> requests;
    const CompiledTimeFunction constant(-3.0, "load", requests);
    Expect(constant.Evaluate(2.0).value == -3.0 &&
               constant.Evaluate(-2.0).derivative_per_second == 0.0 && requests.empty(),
           "a constant has no required step times");
    const CompiledTimeFunction spline(
        TimeCurve{TimeInterpolation::kNaturalCubic, {{-1, 0}, {0, 1}, {1, 0}}}, "load", requests);
    // With x = 1 + t on the left half, y = (3x - x^3)/2.
    for (double t : {1.0, -1.0, 2.0, -0.5, 0.0, -2.0}) {
        const auto [y, rate] = spline.Evaluate(t);
        const double x = std::max(1.0 - std::abs(t), 0.0);
        const double slope = std::abs(t) > 1.0 ? 0.0 : std::copysign(1.5 * (1 - x * x), -t);
        Expect(std::abs(y - x * (3 - x * x) / 2) < 1e-14 && std::abs(rate - slope) < 1e-14,
               "natural spline has one-sided endpoint slopes and flat extensions");
    }
    requests.clear();
    const CompiledTimeFunction uniform(
        TimeCurve{TimeInterpolation::kNaturalCubic, {{0, 0}, {1, 1}, {2.0000000006, 2}, {3, 3}}},
        "uniform", requests);
    Expect(uniform.Evaluate(2).value == 2 &&
               requests[4] == 2000000001 * 1e-9,
           "the spline uses its regular grid but requests the stated knot");
    const CompiledTimeFunction shifted(
        TimeCurve{TimeInterpolation::kNaturalCubic, {{0, 0}, {2.0000000006, 2}}},
        "shifted", requests);
    Expect(shifted.Evaluate(2).value < uniform.Evaluate(2).value,
           "two coincident stops do not snap the table values to the same time");
    requests.clear();
    const CompiledTimeFunction crossing(
        TimeCurve{TimeInterpolation::kNaturalCubic, {{0, -1}, {1, 0}, {2, 0}, {3, 1}}},
        "crossing", requests);
    Expect(requests.size() == 7 && requests[3] == 1.5 &&
               std::abs(crossing.Evaluate(1.25).value - 0.03125) < 1e-14,
           "a cubic can vary between equal endpoints even with the same midpoint value");
    requests.clear();
    const CompiledTimeFunction smooth(
        TimeCurve{TimeInterpolation::kSmoothStep5, {{-2, -1}, {0, 3}, {1, 3}}}, "ramp", requests);
    Expect(requests == std::vector<double>{-2, -1, 0, 1} &&
               smooth.Evaluate(-1).value == 1 && smooth.Evaluate(-1).derivative_per_second == 3.75,
           "only a changing quintic needs its midpoint");
    for (double t : {-3, -2, 0, 1, 2}) {
        const auto [y, rate] = smooth.Evaluate(t);
        Expect(y == (t < 0 ? -1 : 3) && rate == 0, "smooth step knots and extensions");
    }
}

void CheckPrescribedForce() {
    using namespace orvd::forces;
    TwoBodyFixture fixture;
    const auto motion = SampleMotion(fixture);
    const ForceElementEnd world{fixture.model->world_frame()};
    const TimeCurve ramp{TimeInterpolation::kNaturalCubic, {{-1, -4}, {1, 4}}};
    VehicleForceElementCollection elements;
    elements.prescribed_forces = {
        {"actuator", fixture.reference_end, fixture.opposite_end, {{0, 3, 4}, ramp}},
        {"push", world, fixture.opposite_end, {{-3, 0, 4}, -5.0}}};
    const VehicleForcePlan plan(*fixture.model, elements);
    Eigen::VectorXd empty;
    std::vector<AppliedBodyWrench> loads(3);
    std::array<PrescribedForceObservation, 2> samples;
    for (const double time : {0.75, -0.25, 0.0}) {
        plan.CalcAppliedForces(time, *fixture.context, empty, empty, loads, empty);
        plan.CalcPrescribedForceObservations(time, *fixture.context, samples);
        const Eigen::Vector3d force =
            motion.rotation_of_reference_in_world * Eigen::Vector3d(0, 0.6, 0.8) * (4 * time);
        const auto& a = loads[0];
        const auto& c = loads[1];
        Expect((c.force_newtons - force).norm() < 1e-14 && a.force_newtons == -c.force_newtons &&
                   c.torque_about_point_newton_metres.isZero() &&
                   (a.torque_about_point_newton_metres +
                    motion.displacement_in_world.cross(force)).norm() < 1e-14,
               "a moving reference balances force and moment at the opposite point");
        Expect(std::abs(AppliedPower(fixture, loads) -
                        force.dot(motion.rotation_of_reference_in_world *
                                  motion.velocity_in_reference)) < 1e-13,
               "the actuator does work on relative motion in the rotating reference");
        Expect(loads[2].force_newtons.isApprox(Eigen::Vector3d(3, 0, -4)) &&
                   loads[2].point_position_in_body_frame_meters == Eigen::Vector3d(-.41, .29, -.13),
               "a world load acts at the stated offset without rotating with the body");
        Expect(samples[0].applied_force_newtons == 4 * time &&
                   samples[0].force_on_opposite_in_world_newtons == c.force_newtons &&
                   samples[1].application_point_in_world_meters == motion.opposite_point_in_world,
               "the instantaneous force and observation agree at every query time");
    }
    auto& input = elements.prescribed_forces.front().parameters;
    const auto refuse = [&](std::string_view field) {
        try {
            VehicleForcePlan invalid(*fixture.model, elements);
        } catch (const ForceElementValidationError& e) {
            if (e.element_name == "actuator" && std::string_view(e.what()).contains(field)) return;
        }
        Expect(false, "invalid prescribed force must identify the element and the field");
    };
    auto& points = std::get<TimeCurve>(input.force_newtons).points;
    points.back().value = std::numeric_limits<double>::infinity();
    refuse("points row 2 value");
    points.back() = {-1, 4};
    refuse("points row 2 time_seconds");
    points.back().time_seconds = -2;
    refuse("points row 2 time_seconds");
    points.pop_back();
    refuse("force_newtons.points");
    for (const auto type : {TimeInterpolation::kNaturalCubic, TimeInterpolation::kSmoothStep5}) {
        input.force_newtons = TimeCurve{type, {{0, 0}, {100, 0}, {100 + .2e-9, 0}}};
        refuse("points row 3");
        input.force_newtons = TimeCurve{type, {{0, 0}, {1e-9, 1}}};
        refuse("points row 2");
    }
    input.force_newtons = 1.0;
    input.direction_in_reference_frame.setZero();
    refuse("direction_in_reference_frame");
}

void CheckPointPlaneContact() {
    MultibodyModel model;
    orvd::multibody_runtime::RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = 10.0;
    inertia.unit_inertia_moments.setConstant(0.1);
    const auto body = model.AddRigidBody("moving", inertia);
    model.DeclareFreeBody(body);
    model.Finalize();
    auto context = model.CreateDefaultContext();
    const ForceElementEnd world{model.world_frame()}, moving{model.body_frame(body)};
    const orvd::forces::PointPlaneContactParameters parameters{1e5, 5000, 1e-4, 1, 0.004};
    VehicleForceElementCollection elements;
    elements.point_plane_contacts.push_back({"ground", world, moving, parameters});
    const VehicleForcePlan ground(model, std::move(elements));
    Expect(ground.nominal_force_component_count() == 0 &&
               ground.series_spring_damper_force_state_count() == 0 &&
               ground.CalcElasticDeformationJacobian(*context).rows() == 0,
           "unilateral contact has no preload, internal state or bilateral deformation row");

    Eigen::VectorXd positions(7), velocities(6);
    const Eigen::VectorXd empty(0);
    Eigen::VectorXd rates(0);
    AppliedBodyWrench load;
    orvd::forces::PointPlaneContactObservation observation;
    const auto evaluate = [&](const VehicleForcePlan& plan) {
        model.SetGeneralizedState(context.get(), positions, velocities);
        plan.CalcAppliedForces(0.0, *context, empty, empty, {&load, 1}, rates);
        plan.CalcPointPlaneContactObservations(*context, {&observation, 1});
    };
    const auto check = [&](double depth, double rate, double speed, double normal,
                           double friction) {
        positions << 1, 0, 0, 0, 0, 0, depth;
        velocities << 0, 0, 0, speed, 0, rate;
        evaluate(ground);
        const Eigen::Vector3d expected(-friction, 0, -normal);
        Expect((load.force_newtons - expected).norm() < 1e-10 &&
                   load.torque_about_point_newton_metres.isZero() &&
                   (observation.force_on_point_in_world_newtons - expected).norm() < 1e-10,
               "contact point force opposes penetration and slip");
        Expect(observation.penetration_meters == depth &&
                   observation.penetration_rate_meters_per_second == rate &&
                   observation.slip_speed_meters_per_second == (depth > 0 ? speed : 0) &&
                   std::abs(observation.normal_force_newtons - normal) < 1e-10 &&
                   std::abs(observation.tangential_force_newtons - friction) < 1e-10,
               "contact observations distinguish separation from unloading during rebound");
    };
    check(0.001, 0, 0, 100, 0);
    check(0.001, 0, 0.0039, 100, 97.5);
    check(0.001, 0, 0.004, 100, 100);
    check(0.001, 0, 0.0041, 100, 100);
    check(-1e-5, 0.002, 0.001, 0, 0);
    check(0, 0.001, 0.001, 0, 0);
    check(2.5e-5, 0.001, 0.001, 3.75, 0.9375);
    check(5e-5, 0.001, 0.001, 7.5, 1.875);
    check(7.5e-5, 0.001, 0.001, 11.25, 2.8125);
    check(1e-4, 0.001, 0.001, 15, 3.75);
    check(5e-5, -0.003, 0.001, 0, 0);
    check(6e-4, -0.014, 0.001, 0, 0);

    VehicleForceElementCollection reversed;
    reversed.point_plane_contacts.push_back({"platform", moving, world, parameters});
    const VehicleForcePlan platform(model, std::move(reversed));
    positions << 1, 0, 0, 0, -0.2, 0, -0.001;
    velocities << 1, 0, 1, 0, -0.202, 0;
    evaluate(platform);
    Expect(std::abs(observation.slip_speed_meters_per_second - 0.003) < 1e-10,
           "the rotating plane's velocity is taken at the point, not its projection");
    Expect((load.force_newtons - Eigen::Vector3d(0, 75, 100)).norm() < 1e-10 &&
               (observation.force_on_point_in_world_newtons + load.force_newtons).norm() < 1e-10,
           "the moving plane and fixed point receive opposite forces");
    const Eigen::Vector3d moment(-0.075, -20, 15);
    Expect((load.torque_about_point_newton_metres - moment).norm() < 1e-10,
           "the plane carries the moment of the contact force about its origin");
    const double power = velocities.tail<3>().dot(load.force_newtons) +
                         velocities.head<3>().dot(load.torque_about_point_newton_metres);
    Expect(std::abs(power + 0.225) < 1e-10, "sliding dissipates 0.225 W on the rotating plane");
}

void CheckRevoluteSpringDamper() {
    using namespace orvd::forces;
    MultibodyModel model;
    orvd::multibody_runtime::RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = 1.0;
    inertia.unit_inertia_moments.setOnes();
    const auto parent = model.AddRigidBody("parent", inertia);
    const auto child = model.AddRigidBody("child", inertia);
    const auto tip = model.AddRigidBody("tip", inertia);
    model.DeclareFreeBody(parent);
    const ForceElementEnd a{model.body_frame(parent)}, b{model.body_frame(child)};
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
    const auto joint = model.AddRevoluteJoint("hinge", a.frame, b.frame, axis, 0.0);
    const auto tip_joint =
        model.AddRevoluteJoint("tip_joint", b.frame, model.body_frame(tip), axis, 0.0);
    model.Finalize();
    auto context = model.CreateDefaultContext();
    const int q = model.GetJointPositionRange(joint).start();
    const int v = model.GetJointVelocityRange(joint).start();
    Expect(q != v, "the free parent separates the joint position and velocity indices");
    Eigen::VectorXd positions = context->generalized_positions();
    Eigen::VectorXd velocities = context->generalized_velocities();
    const double half = std::sqrt(0.5);
    positions.segment<4>(model.GetFreeBodyPositionRange(parent).start()) << half, 0, 0, half;
    velocities.segment<6>(model.GetFreeBodyVelocityRange(parent).start()) << 1, 2, 3, 4, 5, 6;
    velocities[v] = 0.7;
    velocities[model.GetJointVelocityRange(tip_joint).start()] = -3.0;

    VehicleForceElementCollection elements;
    elements.revolute_spring_dampers = {
        {"spring", a, b, joint, axis, {2.0, 0.1, 1.2, 0.3}},
        {"bias", a, b, joint, axis, {0.0, 0.0, 0.0, -0.4}}};
    const VehicleForcePlan plan(model, elements);
    Expect(plan.required_step_times_seconds().empty() && !plan.has_revolute_spring_damper_curves(),
           "constant hinge inputs request neither step times nor a command table");
    const auto angular_velocity = [&](ForceElementEnd end) {
        return model.CalcFrameSpatialVelocityRelativeToWorldExpressedInWorld(*context, end.frame)
            .angular_velocity_radians_per_second();
    };
    const auto evaluate = [&](double angle) {
        positions[q] = angle;
        model.SetGeneralizedState(context.get(), positions, velocities);
        std::array<RevoluteSpringDamperObservation, 2> values;
        plan.CalcRevoluteSpringDamperObservations(0.0, *context, values);
        const std::array torques{values[0].torque_newton_metres, values[1].torque_newton_metres};
        std::array<AppliedBodyWrench, 4> loads;
        Eigen::VectorXd empty;
        plan.CalcAppliedForces(0.0, *context, empty, empty, loads, empty);
        const double spring = 1.63 - 2.0 * (angle - 0.5);
        Expect(std::abs(torques[0] - spring) < 1e-12 && torques[1] == -0.4,
               "spring torque uses the hinge speed and the second torque stays constant");
        for (int i : {0, 1}) {
            const auto& first = loads[2 * i];
            const auto& second = loads[2 * i + 1];
            const Eigen::Vector3d moment = torques[i] * Eigen::Vector3d::UnitY();
            Expect(first.body == parent && second.body == child && first.force_newtons.isZero() &&
                       second.force_newtons.isZero() &&
                       (first.torque_about_point_newton_metres + moment).norm() < 1e-12 &&
                       (second.torque_about_point_newton_metres - moment).norm() < 1e-12,
                   "the rotated axis carries opposite torques, positive on the child");
            const double power = first.torque_about_point_newton_metres.dot(angular_velocity(a)) +
                                 second.torque_about_point_newton_metres.dot(angular_velocity(b));
            Expect(std::abs(power - torques[i] * velocities[v]) < 1e-12,
                   "the two moving ends deliver the joint torque times the joint speed");
        }
        return loads[1].torque_about_point_newton_metres.y();
    };
    const double first = evaluate(0.5);
    const double next = evaluate(0.5 + 2 * std::numbers::pi);
    Expect(std::abs(first - next - 4 * std::numbers::pi) < 1e-12,
           "one full revolution changes spring torque by two pi times stiffness");
    const auto rates = plan.CalcElasticDeformationJacobian(*context);
    Expect(rates.rows() == 1 && rates.row(0) == Eigen::RowVectorXd::Unit(velocities.size(), v),
           "only the spring contributes a row selecting the hinge speed");

    const TimeCurve ramp{TimeInterpolation::kSmoothStep5, {{0, 0}, {2, 2}}};
    const TimeCurve bias{TimeInterpolation::kNaturalCubic, {{-1, 2}, {3.0000000002, 6}}};
    auto& p = elements.revolute_spring_dampers.front().parameters;
    for (const auto& [angle, torque] :
         {std::pair{true, false}, std::pair{false, true}, std::pair{true, true}}) {
        p.nominal_angle_radians = angle ? TimeValue{ramp} : TimeValue{1.2};
        p.additional_torque_newton_meters = torque ? TimeValue{bias} : TimeValue{0.3};
        const VehicleForcePlan driven(model, elements);
        const auto times = driven.required_step_times_seconds();
        Expect(driven.rate_jump_times_seconds().empty(),
               "a smooth command or a time-varying bias needs no restart");
        Expect(driven.has_revolute_spring_damper_curves() &&
                   times.size() == (angle && torque ? 5 : 3) && std::ranges::count(times, 1.0) == 1,
               "both inputs contribute their own stops and share the rounded midpoint");
        std::array<RevoluteSpringDamperObservation, 2> values;
        driven.CalcRevoluteSpringDamperObservations(1.0, *context, values);
        const auto& load = values[0];
        const double target = angle ? 1.0 : 1.2;
        const double rate = angle ? 1.875 : 0.0;
        const double extra = torque ? 2.0 + 8.0 / 4.0000000002 : 0.3;
        const double expected = extra + 2 * (target - positions[q]) - 0.1 * (0.7 - rate);
        Expect(load.nominal_angle_radians == target &&
                   load.nominal_angular_velocity_radians_per_second == rate &&
                   std::abs(load.additional_torque_newton_metres - extra) < 1e-12 &&
                   std::abs(load.torque_newton_metres - expected) < 1e-12,
               "the torque uses the instantaneous angle, its analytical derivative and the bias");
        std::array<AppliedBodyWrench, 4> loads;
        Eigen::VectorXd empty;
        driven.CalcAppliedForces(1.0, *context, empty, empty, loads, empty);
        Expect(std::abs(loads[1].torque_about_point_newton_metres.y() - expected) < 1e-12,
               "the applied torque follows the same command at a multi-turn position");
    }

    // The first and last stops round outwards. The interior side must still
    // use the slope of the original table, even just outside its endpoints.
    p.stiffness_newton_meters_per_radian = 0;
    p.damping_newton_meter_seconds_per_radian = 1;
    p.additional_torque_newton_meters = 0.0;
    const TimeCurve turn{TimeInterpolation::kNaturalCubic, {{.2e-9, 0}, {1 - .2e-9, 1}}};
    p.nominal_angle_radians = turn;
    elements.revolute_spring_dampers[1].parameters.nominal_angle_radians = bias;
    const VehicleForcePlan driven(model, elements);
    Expect(std::ranges::equal(driven.rate_jump_times_seconds(), std::array{0., 1.}),
           "only the damped spline ends have rate jumps");
    const auto torque = [&](double time, double start) {
        std::array<AppliedBodyWrench, 4> loads;
        Eigen::VectorXd empty;
        driven.CalcAppliedForces(time, *context, empty, empty, loads, empty, start);
        return loads[1].torque_about_point_newton_metres.y();
    };
    const double rate = 1 / (turn.points.back().time_seconds - turn.points.front().time_seconds);
    Expect(std::abs(torque(0, -1) + 0.7) < 1e-12 && std::abs(torque(1, 1) + 0.7) < 1e-12 &&
               std::abs(torque(0, 0) - (rate - 0.7)) < 1e-12 &&
               std::abs(torque(1, 0) - (rate - 0.7)) < 1e-12,
           "each rounded stop has a held side and a moving side");
}

void CheckPointToPointLinearRefusals() {
    const TwoBodyFixture fixture;
    const PointToPointLinearSpringDamper valid{
        "coupler", fixture.reference_end, fixture.opposite_end, {0.8, 8.0e6, 1.3e5}};
    const auto rejects = [&](const PointToPointLinearSpringDamper& element) {
        try {
            VehicleForcePlan plan(*fixture.model, WithPointToPointLinearElements({element}));
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    using Parameters = orvd::forces::PointToPointLinearSpringDamperParameters;
    for (const auto member :
         {&Parameters::nominal_length_meters, &Parameters::stiffness_newtons_per_meter,
          &Parameters::damping_newton_seconds_per_meter}) {
        for (const double value : {-1.0, std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::quiet_NaN()}) {
            auto invalid = valid;
            invalid.parameters.*member = value;
            Expect(rejects(invalid), "parallel law rejects negative and nonfinite parameters");
        }
    }
    auto element = valid;
    element.parameters.nominal_length_meters = 0.0;
    Expect(rejects(element), "parallel law requires positive nominal length");
    element = valid;
    element.parameters.stiffness_newtons_per_meter = 0.0;
    element.parameters.damping_newton_seconds_per_meter = 0.0;
    Expect(!rejects(element), "parallel law allows zero stiffness and damping");
    element = valid;
    element.opposite_end = fixture.same_body_end;
    Expect(!rejects(element), "parallel law accepts different frames on one body");
    element = valid;
    element.reference_end.frame =
        fixture.model->body_frame(fixture.model->GetRigidBodyByName("first"));
    element.opposite_end.frame =
        fixture.model->body_frame(fixture.model->GetRigidBodyByName("second"));
    const VehicleForcePlan plan(*fixture.model, WithPointToPointLinearElements({element}));
    const auto coincident = fixture.model->CreateDefaultContext();
    std::vector<PointToPointLinearSpringDamperObservation> observations(1);
    bool rejected = false;
    try {
        plan.CalcPointToPointLinearSpringDamperObservations(*coincident, observations);
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    Expect(rejected, "parallel observation rejects coincident attachment points");
    rejected = false;
    Eigen::VectorXd empty(0);
    std::vector<AppliedBodyWrench> wrenches(2);
    try {
        plan.CalcAppliedForces(0.0, *coincident, empty, empty, wrenches, empty);
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    Expect(rejected, "parallel force evaluation rejects coincident attachment points");
}

void CheckPointToPointSeriesRefusals() {
    using Damper = PointToPointSeriesSpringBilinearDamper;
    const TwoBodyFixture fixture;
    const PointToPointSeriesSpringBilinearDamper valid{
        "point_to_point_series", fixture.reference_end, fixture.opposite_end,
        {2000.0, 500.0, 100.0, 125.0}};
    const auto rejects = [&](const Damper& element) {
        try {
            VehicleForcePlan plan(*fixture.model,
                                  WithPointToPointSeriesElements({element}));
        } catch (const std::invalid_argument& error) {
            return std::string_view(error.what()).find(element.name) !=
                   std::string_view::npos;
        }
        return false;
    };
    using Parameters = orvd::forces::PointToPointSeriesSpringBilinearDamperParameters;
    for (const auto member :
         {&Parameters::series_stiffness_newtons_per_meter,
          &Parameters::damping_below_knee_newton_seconds_per_meter, &Parameters::knee_force_newtons,
          &Parameters::damping_above_knee_newton_seconds_per_meter}) {
        for (const double value : {0.0, -1.0,
                                   std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::quiet_NaN()}) {
            auto element = valid;
            element.parameters.*member = value;
            Expect(rejects(element),
                   "each bilinear constant must be finite and strictly positive");
        }
    }
    auto invalid = valid;
    invalid.parameters.damping_below_knee_newton_seconds_per_meter = 1.0e-308;
    Expect(rejects(invalid), "overflowing inner relaxation rate is rejected");
    invalid = valid;
    invalid.parameters.damping_above_knee_newton_seconds_per_meter = 1.0e-308;
    Expect(rejects(invalid), "overflowing outer relaxation rate is rejected");
    invalid = valid;
    invalid.parameters.series_stiffness_newtons_per_meter = 1.0;
    invalid.parameters.damping_below_knee_newton_seconds_per_meter = 1.0e-300;
    invalid.parameters.knee_force_newtons = 1.0e9;
    Expect(rejects(invalid), "overflowing knee velocity is rejected");
    auto same_body = valid;
    same_body.opposite_end = fixture.same_body_end;
    const VehicleForcePlan same_body_plan(*fixture.model, WithPointToPointSeriesElements({same_body}));
    Expect(same_body_plan.body_wrench_count() == 2, "bilinear damper accepts different frames on one body");

    auto coincident = valid;
    coincident.reference_end.frame = fixture.model->body_frame(
        fixture.model->GetRigidBodyByName("first"));
    coincident.opposite_end.frame = fixture.model->body_frame(
        fixture.model->GetRigidBodyByName("second"));
    VehicleForcePlan plan(*fixture.model,
                         WithPointToPointSeriesElements({coincident}));
    const auto context = fixture.model->CreateDefaultContext();
    Eigen::VectorXd state = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd derivative(1);
    const Eigen::VectorXd nominal(0);
    std::vector<AppliedBodyWrench> wrenches(2);
    bool rejected_coincidence = false;
    try {
        plan.CalcAppliedForces(0.0, *context, state, nominal, wrenches, derivative);
    } catch (const std::runtime_error& error) {
        rejected_coincidence =
            std::string_view(error.what()).find(coincident.name) !=
            std::string_view::npos;
    }
    Expect(rejected_coincidence,
           "coincident endpoints reject evaluation without a fabricated direction");
}

void CheckElasticDeformationJacobian() {
    TwoBodyFixture fixture;
    const auto& model = *fixture.model;
    const auto reference = fixture.reference_end;
    const auto opposite = fixture.opposite_end;
    const ForceElementEnd origin{model.world_frame()};
    const Eigen::Vector3d damping(1, 2, 3);
    VehicleForceElementCollection elements;
    elements.translational_spring_dampers.push_back(
        {"translation", reference, opposite, {Eigen::Vector3d(7, 0, 8), damping}});
    elements.reference_frame_linear_bushings.push_back(
        {"bushing", reference, opposite, {Eigen::Vector3d(0, 4, 0), damping, damping}});
    elements.point_to_point_linear_spring_dampers.push_back(
        {"linear", reference, opposite, {0.5, 100, 2}});
    elements.point_to_point_hysteretic_springs.push_back(
        {"hysteretic", reference, origin, {0.5, 100, 0.2, 1}});
    elements.roll_spring_damper_couples.push_back({"roll", reference, opposite, {2, 3}});
    elements.series_spring_viscous_dampers.push_back(
        {"series", reference, opposite, ForceElementAxis::kLongitudinal, {8, 2}});
    const VehicleForcePlan plan(model, std::move(elements));
    const auto rates = plan.CalcElasticDeformationJacobian(*fixture.context);
    const int nv = model.num_generalized_velocities();
    Expect(rates.rows() == 6 && rates.cols() == nv,
           "damping alone and steady series forces impose no deformation rate");
    if (rates.rows() != 6 || rates.cols() != nv) {
        return;
    }

    const Eigen::VectorXd q = fixture.context->generalized_positions();
    Eigen::VectorXd qdot(q.size());
    const auto deformations = [&](double dt) {
        Eigen::VectorXd positions = q + dt * qdot;
        positions.segment<4>(0).normalize();
        positions.segment<4>(7).normalize();
        model.SetGeneralizedPositions(fixture.context.get(), positions);
        const auto sample = SampleMotion(fixture);
        const auto& d = sample.displacement_in_reference;
        Eigen::VectorXd values(6);
        values << d.x(), d.z(), d.y(), sample.displacement_in_world.norm(),
            sample.reference_point_in_world.norm(), sample.rotation_of_opposite_in_reference(2, 1);
        return values;
    };
    constexpr double h = 1e-5;
    for (int j = 0; j < nv; ++j) {
        model.SetGeneralizedPositions(fixture.context.get(), q);
        model.MapGeneralizedVelocitiesToPositionDerivatives(
            *fixture.context, Eigen::VectorXd::Unit(nv, j), &qdot);
        const Eigen::VectorXd difference = (deformations(h) - deformations(-h)) / (2 * h);
        Expect((rates.col(j) - difference).norm() < 1e-8,
               "elastic rates match differences of the deformations along velocity " +
                   std::to_string(j));
    }
}

// The welded support carries a marker at exactly the same pose as the world marker.
// Each law must deliver the same wrench to the moving body whichever support it uses.
void CheckWorldEnds() {
    MultibodyModel model;
    orvd::multibody_runtime::RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = 1.0;
    inertia.unit_inertia_moments.setOnes();
    const auto body = model.AddRigidBody("moving", inertia);
    const auto support = model.AddRigidBody("support", inertia);
    model.AddWeldJoint("weld", model.world_frame(), model.body_frame(support));
    model.DeclareFreeBody(body);
    orvd::multibody_runtime::FixedFramePoseParameters pose;
    pose.p_PoFo_P = Eigen::Vector3d(0, 0, 1);
    const ForceElementEnd tip{model.AddFixedFrame("tip", body, pose)};
    pose.p_PoFo_P.y() = 1.0;
    pose.R_PF << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    const ForceElementEnd fixed{model.AddFixedFrame("fixed", support, pose)};
    const ForceElementEnd anchor{
        model.AddFixedFrame("anchor", orvd::multibody_model::WorldFrameOwner{}, pose)};
    model.Finalize();
    auto context = model.CreateDefaultContext();
    Eigen::VectorXd velocity(6);
    velocity << 1, 2, 3, 4, 5, 6;
    model.SetGeneralizedVelocities(context.get(), velocity);

    const auto all_families = [](ForceElementEnd reference, ForceElementEnd opposite) {
        VehicleForceElementCollection elements;
        const Eigen::Vector3d coefficients(1, 2, 3);
        elements.translational_spring_dampers.push_back(
            {"translation", reference, opposite, {coefficients, coefficients}});
        elements.roll_spring_damper_couples.push_back({"roll", reference, opposite, {2, 3}});
        elements.series_spring_viscous_dampers.push_back(
            {"series", reference, opposite, ForceElementAxis::kLongitudinal, {8, 2}});
        elements.point_to_point_series_spring_bilinear_dampers.push_back(
            {"bilinear", reference, opposite, {8, 2, 1, 4}});
        elements.point_to_point_linear_spring_dampers.push_back(
            {"linear", reference, opposite, {0.5, 100, 2}});
        elements.point_to_point_hysteretic_springs.push_back(
            {"hysteretic", reference, opposite, {0.5, 100, 0.2, 1}});
        elements.saturated_piecewise_linear_dampers.push_back(
            {"damper", reference, opposite, ForceElementAxis::kLateral, {{{0, 0}, {2, 5}}}});
        elements.reference_frame_linear_bushings.push_back(
            {"bushing", reference, opposite, {coefficients, coefficients, coefficients}});
        elements.point_plane_contacts.push_back(
            {"contact", reference, opposite, {1e5, 5000, 1e-4, 1, 0.004}});
        return elements;
    };
    // Of the translational spring-damper, then of the hysteretic spring.
    const Eigen::Vector4d nominal_forces(4, 5, 6, 7);
    const auto evaluate = [&](const VehicleForcePlan& plan, Eigen::VectorXd& derivatives) {
        const Eigen::Vector2d states(2, 3);
        std::vector<AppliedBodyWrench> loads(plan.body_wrench_count());
        plan.CalcAppliedForces(0.0, *context, states, nominal_forces, loads, derivatives);
        return loads;
    };
    for (bool reference_is_world : {false, true}) {
        const auto connected_to = [&](ForceElementEnd end) {
            return reference_is_world ? all_families(end, tip) : all_families(tip, end);
        };
        VehicleForcePlan world_plan(model, connected_to(anchor));
        VehicleForcePlan body_plan(model, connected_to(fixed));
        Eigen::VectorXd world_rates(2), body_rates(2);
        const auto loads = evaluate(world_plan, world_rates);
        const auto both = evaluate(body_plan, body_rates);
        Expect(loads.size() == 9 && both.size() == 18 && world_rates.isApprox(body_rates),
               "each world connection writes one load and retains its internal force derivative");
        for (std::size_t i = 0; i < loads.size(); ++i) {
            const auto& expected = both.at(2 * i + (reference_is_world ? 1 : 0));
            const auto& actual = loads[i];
            Expect(actual.body == body && expected.body == body &&
                       actual.point_position_in_body_frame_meters == Eigen::Vector3d::UnitZ() &&
                       actual.force_newtons.isApprox(expected.force_newtons) &&
                       actual.torque_about_point_newton_metres.isApprox(expected.torque_about_point_newton_metres),
                   "a moving offset point receives the same force and couple from a fixed world or body frame");
        }
        // The moving tip travels at (6, 4, 6), and the support is one metre along +Y.
        PointToPointLinearSpringDamperObservation linear;
        PointToPointHystereticSpringObservation hysteretic;
        world_plan.CalcPointToPointLinearSpringDamperObservations(*context, {&linear, 1});
        world_plan.CalcPointToPointHystereticSpringObservations(*context, nominal_forces,
                                                                {&hysteretic, 1});
        Expect(linear.length_meters == 1 && linear.length_rate_meters_per_second == -4 &&
                   linear.force_newtons == 42 && hysteretic.length_meters == 1 &&
                   hysteretic.length_rate_meters_per_second == -4 &&
                   hysteretic.spring_force_newtons == 57 && hysteretic.force_newtons == 45.6,
               "length, rate and tensile force observations use both frames in either order");
        if (reference_is_world) {
            // The support's first axis points along +Y: 4 m/s along it, -4 m/s along the line.
            const Eigen::Vector2d steady(2 * 4, -(1 + 4 * (4 - 0.5)));
            Expect(world_plan.series_force_name(0) == "series" &&
                       world_plan.series_force_name(1) == "bilinear" &&
                       world_plan.CalcSteadySeriesForces(*context).isApprox(steady),
                   "steady series forces follow each damper's own law, in state order");
        }
    }

    const ForceElementEnd origin{model.world_frame()};
    VehicleForcePlan stationary(model, all_families(origin, anchor));
    Eigen::VectorXd rates(2);
    const auto loads = evaluate(stationary, rates);
    Expect(loads.empty() && rates[0] == -8 && rates[1] == -8,
           "world-to-world elements have zero load slots and still evaluate both series laws");

    // All four combinations in one family, with the zero-slot entry between live entries.
    const auto constant_force = [](std::string name, ForceElementEnd reference, ForceElementEnd opposite) {
        return TranslationalSpringDamper{std::move(name), reference, opposite};
    };
    VehicleForcePlan mixed(model, WithTranslationalElements({
        constant_force("both", tip, fixed), constant_force("neither", origin, anchor),
        constant_force("opposite", anchor, tip), constant_force("reference", tip, anchor)}));
    Eigen::VectorXd nominal(12);
    nominal << 1, 0, 0, 2, 0, 0, 10, 0, 0, 10, 0, 0;
    const Eigen::VectorXd empty(0);
    Eigen::VectorXd no_rates(0);
    std::vector<AppliedBodyWrench> mixed_loads(mixed.body_wrench_count());
    mixed.CalcAppliedForces(0.0, *context, empty, nominal, mixed_loads, no_rates);
    Expect(mixed_loads.size() == 4 && mixed_loads.at(0).force_newtons == Eigen::Vector3d::UnitX() &&
               mixed_loads.at(1).force_newtons == -Eigen::Vector3d::UnitX() &&
               mixed_loads.at(2).force_newtons == Eigen::Vector3d(0, -10, 0) &&
               mixed_loads.at(2).torque_about_point_newton_metres.isZero(0),
           "a rotated world reference gives the opposite body minus its local X force in world axes");
    const auto& load = mixed_loads.at(3);
    const Eigen::Vector3d moment_at_origin =
        load.torque_about_point_newton_metres + load.point_position_in_body_frame_meters.cross(load.force_newtons);
    const double power = load.force_newtons.dot(velocity.tail<3>()) + moment_at_origin.dot(velocity.head<3>());
    Expect(load.force_newtons == Eigen::Vector3d(10, 0, 0) &&
               load.torque_about_point_newton_metres == Eigen::Vector3d(0, 0, -10) &&
               moment_at_origin == Eigen::Vector3d(0, 10, -10) && power == 30,
           "the body reference keeps its support moment, offset lever arm and virtual power");
}

void CheckSameBodyEnds() {
    const TwoBodyFixture fixture;
    const VehicleForcePlan plan(*fixture.model, WithTranslationalElements({
        {"same_body", fixture.reference_end, fixture.same_body_end}}));
    Eigen::VectorXd derivatives(0);
    const auto loads = Evaluate(fixture, plan, Eigen::VectorXd(0), Eigen::Vector3d(10, 0, 0),
                                derivatives);
    const auto body = fixture.model->CalcFrameOriginAsBodyFixedPoint(
        *fixture.context, fixture.reference_end.frame).value().body;
    Expect(loads.size() == 2 && loads.at(0).body == body && loads.at(1).body == body,
           "different frames on one body write two loads to that body");
    const auto pose = fixture.model->CalcPoseInWorld(*fixture.context, body);
    const Eigen::Vector3d moment_centre(0.83, -1.27, 0.44);
    Eigen::Vector3d net_moment = Eigen::Vector3d::Zero();
    for (const auto& load : loads) {
        const Eigen::Vector3d arm = pose.translation() - moment_centre +
                                    pose.rotation() * load.point_position_in_body_frame_meters;
        net_moment += load.torque_about_point_newton_metres + arm.cross(load.force_newtons);
    }
    Expect(loads.at(0).force_newtons.norm() > 9.0 &&
               loads.at(0).torque_about_point_newton_metres.norm() > 1.0 &&
               loads.at(0).force_newtons == -loads.at(1).force_newtons &&
               net_moment.norm() < 1.e-12,
           "the two loads balance force and moment about an arbitrary point");
}

void CheckPlanRefusals() {
    const TwoBodyFixture fixture;
    const auto refuses = [](auto&& build, const std::string& description) {
        try {
            build();
        } catch (const std::exception&) {
            return;
        }
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    };
    const auto refusal_mentions = [](auto&& build, std::string_view fragment,
                                     const std::string& description) {
        try {
            build();
        } catch (const std::exception& error) {
            if (std::string_view(error.what()).find(fragment) !=
                std::string_view::npos) {
                return;
            }
        }
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    };
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithTranslationalElements({TranslationalSpringDamper{
                    "same_end", fixture.reference_end, fixture.reference_end,
                    {Eigen::Vector3d::Ones(), Eigen::Vector3d::Zero()}}}));
        },
        "an element naming one frame as both ends is refused");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithSeriesElements({SeriesSpringViscousDamper{
                    "zero_series", fixture.reference_end,
                    fixture.opposite_end, ForceElementAxis::kLateral, {0.0,
                    1000.0}}}));
        },
        "a series element with zero stiffness is refused: it has no time "
        "constant and belongs to another family");
    refusal_mentions(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithSeriesElements({SeriesSpringViscousDamper{
                    "overflowing_series", fixture.reference_end,
                    fixture.opposite_end, ForceElementAxis::kLateral, {1.0e9,
                    1.0e-300}}}));
        },
        "overflowing_series",
        "a series element whose stiffness-to-damping ratio overflows is "
        "refused by name before it can produce NaN");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithClippedElements({SaturatedPiecewiseLinearDamper{
                    "unordered_curve", fixture.reference_end,
                    fixture.opposite_end, ForceElementAxis::kLateral,
                    {{SaturatedPiecewiseLinearDamperPoint{0.0, 0.0},
                      SaturatedPiecewiseLinearDamperPoint{0.02, 12000.0},
                      SaturatedPiecewiseLinearDamperPoint{0.01, 9000.0}}}}}));
        },
        "a curve whose velocities do not ascend is refused");
    refuses(
        [&] {
            SaturatedPiecewiseLinearDamper empty;
            empty.name = "empty_curve";
            static_cast<void>(
                VehicleForcePlan::SaturatedPiecewiseLinearDamperForce(empty,
                                                                       0.0));
        },
        "the public constitutive sampler rejects an empty raw curve instead "
        "of dereferencing it");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithClippedElements({SaturatedPiecewiseLinearDamper{
                    "missing_origin", fixture.reference_end,
                    fixture.opposite_end, ForceElementAxis::kLateral,
                    {{SaturatedPiecewiseLinearDamperPoint{0.01, 500.0},
                      SaturatedPiecewiseLinearDamperPoint{0.02, 12000.0}}}}}));
        },
        "a curve that does not start at the origin is refused");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithTranslationalElements({TranslationalSpringDamper{
                    "", fixture.reference_end, fixture.opposite_end,
                    {Eigen::Vector3d::Ones(), Eigen::Vector3d::Zero()}}}));
        },
        "an empty force-element name is refused");
    refuses(
        [&] {
            VehicleForceElementCollection elements;
            elements.translational_spring_dampers = {
                TranslationalSpringDamper{
                    "duplicate", fixture.reference_end, fixture.opposite_end,
                    {Eigen::Vector3d::Ones(), Eigen::Vector3d::Zero()}}};
            elements.series_spring_viscous_dampers = {
                SeriesSpringViscousDamper{
                    "duplicate", fixture.reference_end, fixture.opposite_end,
                    ForceElementAxis::kLateral, {1000.0, 100.0}}};
            VehicleForcePlan plan(
                *fixture.model, std::move(elements));
        },
        "force-element names are unique across constitutive families");
    refusal_mentions(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithTranslationalElements({TranslationalSpringDamper{
                    "active_spring", fixture.reference_end,
                    fixture.opposite_end, {Eigen::Vector3d(-1.0, 2.0, 3.0),
                    Eigen::Vector3d::Zero()}}}));
        },
        "active_spring",
        "a negative translational stiffness is refused with the element name");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithRollElements({RollSpringDamperCouple{
                    "active_roll", fixture.reference_end,
                    fixture.opposite_end, {1000.0, -1.0}}}));
        },
        "a negative roll damping coefficient is refused");
    refuses(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithClippedElements({SaturatedPiecewiseLinearDamper{
                    "active_curve", fixture.reference_end,
                    fixture.opposite_end, ForceElementAxis::kLateral,
                    {{SaturatedPiecewiseLinearDamperPoint{0.0, 0.0},
                      SaturatedPiecewiseLinearDamperPoint{0.02, -10.0}}}}}));
        },
        "a negative force on the non-negative half of a damper curve is "
        "refused");
    refusal_mentions(
        [&] {
            VehicleForcePlan plan(
                *fixture.model,
                WithBushingElements({ReferenceFrameLinearBushing{
                    "active_bushing", fixture.reference_end,
                    fixture.opposite_end, {Eigen::Vector3d::Constant(1.0e8),
                    Eigen::Vector3d::Constant(100.0),
                    Eigen::Vector3d(100.0, -1.0, 100.0)}}}));
        },
        "active_bushing",
        "a negative bushing coefficient is refused with the element name");
}

}  // namespace

int main() {
    try {
        CheckFullWrenchAndPower();
        CheckReferenceFrameBushing();
        CheckTranslationalEnergyIdentity();
        CheckSeriesEnergyIdentity();
        CheckClippedDamperLawAndDissipation();
        CheckRollCoupleAndItsFiniteAttitudeResidual();
        CheckSeriesAnalyticDerivative();
        CheckPointToPointSeriesLawAndWrenches();
        CheckPointToPointSeriesRefusals();
        CheckPointToPointLinearLawAndWrenches();
        CheckPointToPointLinearRefusals();
        CheckPointToPointHystereticLawAndWrenches();
        CheckTimeFunctions();
        CheckPrescribedForce();
        CheckPointPlaneContact();
        CheckRevoluteSpringDamper();
        CheckElasticDeformationJacobian();
        CheckWorldEnds();
        CheckSameBodyEnds();
        CheckPlanRefusals();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle force elements failed: %s\n",
                     error.what());
        return 1;
    }
    if (failure_count != 0) {
        std::printf("%d vehicle force element checks failed\n", failure_count);
        return 1;
    }
    std::printf("vehicle force elements verified\n");
    return 0;
}
