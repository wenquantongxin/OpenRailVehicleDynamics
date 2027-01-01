#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include <Eigen/Dense>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_assembly_description.h"

namespace {

using orvd::multibody_model::AppliedBodyWrench;
using orvd::multibody_model::AppliedPrismaticJointForce;
using orvd::multibody_model::AppliedRevoluteJointTorque;
using orvd::multibody_model::MultibodyModel;
using orvd::multibody_model::RigidBodyHandle;
using orvd::multibody_runtime::RigidBodyInertiaParameters;
using orvd::system_assembly::CompiledSystemPlan;
using orvd::system_assembly::SystemAssemblyDescription;
using orvd::system_assembly::SystemInstance;

static_assert(!std::is_copy_constructible_v<CompiledSystemPlan>);
static_assert(!std::is_move_constructible_v<CompiledSystemPlan>);
static_assert(std::is_constructible_v<CompiledSystemPlan, SystemInstance&>);
static_assert(!std::is_constructible_v<CompiledSystemPlan, SystemInstance&&>);
static_assert(
    !std::is_constructible_v<CompiledSystemPlan, const SystemInstance&&>);

int failure_count = 0;

void Expect(bool condition, const char* description) {
    if (!condition) {
        std::printf("FAIL %s\n", description);
        ++failure_count;
    }
}

void ExpectNear(double actual, double expected, const char* description) {
    const double tolerance = 256.0 * std::numeric_limits<double>::epsilon() *
                             std::max(1.0, std::abs(expected));
    Expect(std::abs(actual - expected) <= tolerance, description);
}

template <typename Function>
void ExpectInvalidArgument(Function&& function, const char* description) {
    bool refused = false;
    try {
        function();
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused, description);
}

RigidBodyInertiaParameters MakeInertia() {
    RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = 2.0;
    inertia.center_of_mass_in_body_frame.setZero();
    inertia.unit_inertia_moments = Eigen::Vector3d(0.4, 0.45, 0.5);
    inertia.unit_inertia_products.setZero();
    return inertia;
}

struct Fixture {
    MultibodyModel model;
    RigidBodyHandle body;
    orvd::multibody_model::JointHandle joint;

    Fixture() {
        body = model.AddRigidBody("body", MakeInertia());
        joint = model.AddRevoluteJoint(
            "joint", model.world_frame(), model.body_frame(body),
            Eigen::Vector3d::UnitZ(), 0.3);
        model.SetGravityVector(Eigen::Vector3d::Zero());
        model.Finalize();
    }
};

void CheckStaticEvaluationAndStatePurity() {
    Fixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    Expect(plan.derivative_component() == system.multibody_component(),
           "the frozen order ends in the admitted multibody component");
    Expect(!plan.NextRequiredStepTime(0.0, 1.0), "a system without a force plan requests no stops");

    auto context = system.CreateDefaultRuntimeContext(0.0);
    const auto component = system.GetMultibodyComponentView(
        *context, system.multibody_component());
    Eigen::VectorXd positions(1);
    positions << 0.4;
    Eigen::VectorXd velocities(1);
    velocities << 2.0;
    fixture.model.SetGeneralizedPositions(&component.context(), positions);
    fixture.model.SetGeneralizedVelocities(&component.context(), velocities);
    const Eigen::VectorXd accepted_positions =
        context->generalized_positions();
    const Eigen::VectorXd accepted_velocities =
        context->generalized_velocities();

    Eigen::VectorXd derivatives(2);
    plan.CalcStateTimeDerivatives(*context, derivatives);
    ExpectNear(derivatives[0], 2.0,
               "the static plan evaluates qdot = N(q)v first");
    // Izz = mass * unit Izz = 1.0; damping contributes -0.3 * 2. The system
    // carries no call-time applied force, so the joint torque that used to be
    // passed here is gone and only damping remains.
    ExpectNear(derivatives[1], -0.6,
               "the static plan assembles forces and evaluates vdot once");
    Expect(context->generalized_positions() == accepted_positions,
           "a successful derivative trial does not write accepted q");
    Expect(context->generalized_velocities() == accepted_velocities,
           "a successful derivative trial does not write accepted v");

    fixture.model.SetRevoluteJointDampingCoefficient(
        &component.context(), fixture.joint, 0.5);
    Eigen::VectorXd accepted_damping_force(1);
    fixture.model.CalcJointDampingAppliedGeneralizedForces(
        component.context(), accepted_damping_force);
    plan.CalcStateTimeDerivatives(*context, derivatives);
    ExpectNear(derivatives[1], -1.0,
               "the next static evaluation reads context-local damping");
    Eigen::VectorXd observed_damping_force(1);
    fixture.model.CalcJointDampingAppliedGeneralizedForces(
        component.context(), observed_damping_force);
    Expect(observed_damping_force == accepted_damping_force,
           "a successful evaluation does not write physical parameters");

    // The call-time applied-force entry point lives one layer below: the system
    // has no such input, and a caller who wants an arbitrary wrench for research
    // or for a unit test reaches the facade directly. These three refusals are
    // therefore stated against the facade, which still owns them.
    Eigen::VectorXd facade_derivatives(2);
    const std::array invalid_torque{AppliedRevoluteJointTorque{
        fixture.joint, std::numeric_limits<double>::quiet_NaN()}};
    ExpectInvalidArgument(
        [&] {
            fixture.model.CalcStateTimeDerivatives(
                component.context(), {}, invalid_torque, {},
                component.forward_dynamics_workspace(), facade_derivatives);
        },
        "an invalid revolute torque trial fails explicitly");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::array invalid_body_wrench{AppliedBodyWrench{
        fixture.body, Eigen::Vector3d::Zero(), fixture.model.world_frame(),
        Eigen::Vector3d::Zero(), Eigen::Vector3d(nan, 0.0, 0.0)}};
    ExpectInvalidArgument(
        [&] {
            fixture.model.CalcStateTimeDerivatives(
                component.context(), invalid_body_wrench, {}, {},
                component.forward_dynamics_workspace(), facade_derivatives);
        },
        "the facade rejects an invalid body wrench");
    const std::array wrong_kind_prismatic_force{
        AppliedPrismaticJointForce{fixture.joint, 1.0}};
    ExpectInvalidArgument(
        [&] {
            fixture.model.CalcStateTimeDerivatives(
                component.context(), {}, {}, wrong_kind_prismatic_force,
                component.forward_dynamics_workspace(), facade_derivatives);
        },
        "the facade rejects a wrong-kind prismatic force");

    // And the plan itself refuses an output of the wrong length before it
    // evaluates anything.
    Eigen::VectorXd wrong_size(3);
    wrong_size.setConstant(11.0);
    ExpectInvalidArgument(
        [&] { plan.CalcStateTimeDerivatives(*context, wrong_size); },
        "the plan refuses a derivative output of the wrong size");
    Expect(wrong_size == Eigen::VectorXd::Constant(3, 11.0),
           "that refusal precedes any write to the output");

    Expect(context->generalized_positions() == accepted_positions,
           "rejected derivative trials do not write accepted q");
    Expect(context->generalized_velocities() == accepted_velocities,
           "rejected derivative trials do not write accepted v");
    fixture.model.CalcJointDampingAppliedGeneralizedForces(
        component.context(), observed_damping_force);
    Expect(observed_damping_force == accepted_damping_force,
           "rejected derivative trials do not write physical parameters");

    auto other_context = system.CreateDefaultRuntimeContext(0.0);
    plan.CalcStateTimeDerivatives(*other_context, derivatives);
    ExpectNear(derivatives[0], 0.0,
               "each accepted context is evaluated through its own state");
}

void CheckStateDerivativeWithoutBodyWrenches() {
    MultibodyModel model;
    orvd::multibody_runtime::FixedFramePoseParameters pose;
    pose.p_PoFo_P = Eigen::Vector3d::UnitX();
    const auto anchor = model.AddFixedFrame("anchor", orvd::multibody_model::WorldFrameOwner{}, pose);
    const auto body = model.AddRigidBody("body", MakeInertia());
    model.AddWeldJoint("support", model.world_frame(), model.body_frame(body));
    model.Finalize();

    orvd::forces::VehicleForceElementCollection elements;
    elements.series_spring_viscous_dampers.push_back({
        "series", {model.world_frame()}, {anchor}, orvd::forces::ForceElementAxis::kLongitudinal,
        {8.0, 2.0}});
    const orvd::forces::VehicleForcePlan vehicle(model, std::move(elements));
    const SystemAssemblyDescription description(model, {.vehicle = &vehicle});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto context = system.CreateDefaultRuntimeContext(0.0);
    system.SetContinuousState(*context, Eigen::VectorXd::Constant(1, 3.0));

    Eigen::VectorXd derivatives(1);
    plan.CalcStateTimeDerivatives(*context, derivatives);
    Expect(system.body_wrench_layout().size() == 0,
           "a series element between two world frames has no body wrenches");
    ExpectNear(derivatives[0], -12.0,
               "the internal force relaxes at -k*z/c even with an empty wrench slice");
}

void CheckJointReactionAtCurrentSpringForce() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("body", MakeInertia());
    const auto weld = model.AddWeldJoint("support", model.world_frame(),
                                         model.body_frame(body));
    model.SetGravityVector({0.0, 0.0, -10.0});
    orvd::multibody_runtime::FixedFramePoseParameters offset;
    offset.p_PoFo_P = Eigen::Vector3d::UnitX();
    const auto mount = model.AddFixedFrame("mount", body, offset);
    model.Finalize();

    orvd::forces::VehicleForceElementCollection elements;
    elements.series_spring_viscous_dampers.push_back({
        "spring", {model.world_frame()}, {mount}, orvd::forces::ForceElementAxis::kLateral,
        {8.0, 2.0}});
    const orvd::forces::VehicleForcePlan springs(model, std::move(elements));
    const SystemAssemblyDescription description(model, {.vehicle = &springs});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto context = system.CreateDefaultRuntimeContext(0.0);

    // The opposite end receives -F along Y at x=1 m. Query directly after
    // each state change, without a derivative trial to populate a force cache.
    for (const double spring_force : {3.0, -7.0}) {
        system.SetContinuousState(*context, Eigen::VectorXd::Constant(1, spring_force));
        const auto reactions = plan.CalcJointReactions(*context);
        Expect(reactions.size() == 1 && reactions.front().joint == weld,
               "a fixed support has a reaction despite having no joint coordinates");
        const auto& reaction = reactions.at(0);
        Expect((reaction.force_in_world_newtons -
                Eigen::Vector3d(0.0, spring_force, 20.0)).norm() < 1e-12,
               "the support balances gravity and the current spring load");
        Expect((reaction.torque_in_world_newton_metres -
                Eigen::Vector3d(0.0, 0.0, spring_force)).norm() < 1e-12,
               "the support moment balances the current offset spring load");
    }
}

void CheckPrescribedLoadAtCurrentTime() {
    MultibodyModel model;
    const auto arm = model.AddRigidBody("arm", MakeInertia());
    model.AddRevoluteJoint("hinge", model.world_frame(), model.body_frame(arm),
                           Eigen::Vector3d::UnitZ(), 0.0);
    orvd::multibody_runtime::FixedFramePoseParameters offset;
    offset.p_PoFo_P = Eigen::Vector3d::UnitX();
    const auto tip = model.AddFixedFrame("tip", arm, offset);
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    orvd::forces::VehicleForceElementCollection elements;
    const orvd::forces::TimeCurve ramp{orvd::forces::TimeInterpolation::kNaturalCubic,
                                        {{0, 0}, {1, 8}}};
    elements.prescribed_forces.push_back(
        {"load", {model.world_frame()}, {tip}, {{0, 1, 0}, ramp}});
    const orvd::forces::TimeCurve zero{
        orvd::forces::TimeInterpolation::kSmoothStep5,
        {{-1, 0}, {.5 + .2e-9, 0}, {2, 0}}};
    elements.prescribed_forces.push_back(
        {"zero", {model.world_frame()}, {tip}, {{0, 1, 0}, zero}});
    const orvd::forces::VehicleForcePlan loads(model, std::move(elements));
    const SystemAssemblyDescription description(model, {.vehicle = &loads});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto context = system.CreateDefaultRuntimeContext(0.0);
    Expect(std::ranges::equal(loads.required_step_times_seconds(), std::array{-1., 0., .5, 1., 2.}),
           "combine all tables once, merging coincident ticks");
    Expect(plan.NextRequiredStepTime(0, 2) == .5 && plan.NextRequiredStepTime(.5, 2) == 1 &&
               !plan.NextRequiredStepTime(.5 - .2e-9, 1 + .2e-9) &&
               !plan.NextRequiredStepTime(.5, 1) && plan.NextRequiredStepTime(-1, .5) == 0,
           "each query uses the open interval on the step clock, independent of previous queries");
    for (double time : {1.0, 0.25, 0.0}) {
        system.SetTimeAndContinuousState(*context, time, Eigen::Vector2d::Zero());
        const auto balance = plan.CalcGeneralizedForceBalance(*context, Eigen::VectorXd::Zero(1));
        ExpectNear(balance.vehicle[0], 8 * time, "moment arm uses the instantaneous load");
        ExpectNear(plan.CalcJointReactions(*context).front().force_in_world_newtons.y(),
                   -8 * time, "the hinge balances the current force at the tip");
    }
}

void CheckJointReactionAtCurrentRevoluteSpringTorque() {
    for (const double damping : {0.0, 0.25}) {
        MultibodyModel model;
        auto inertia = MakeInertia();
        inertia.unit_inertia_moments.setConstant(0.38 / inertia.mass_kilograms);
        const auto arm = model.AddRigidBody("arm", inertia);
        const auto parent = model.world_frame(), child = model.body_frame(arm);
        const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
        const auto joint = model.AddRevoluteJoint("hinge", parent, child, axis, damping);
        model.Finalize();

        orvd::forces::VehicleForceElementCollection elements;
        const orvd::forces::TimeCurve angle{orvd::forces::TimeInterpolation::kNaturalCubic,
                                             {{-1, 0.2}, {1, 2.2}}};
        elements.revolute_spring_dampers = {
            {"spring", {parent}, {child}, joint, axis, {2.0, 0.1, angle, 0.3}},
            {"bias", {parent}, {child}, joint, axis, {0.0, 0.0, 0.0, -0.4}}};
        const orvd::forces::VehicleForcePlan springs(model, std::move(elements));
        const SystemAssemblyDescription description(model, {.vehicle = &springs});
        const SystemInstance system(description);
        const CompiledSystemPlan plan(system);
        auto context = system.CreateDefaultRuntimeContext(0.0);
        for (double speed : {0.0, 2.0}) {
            const double time = speed / 4;
            system.SetTimeAndContinuousState(*context, time, Eigen::Vector2d(0.5, speed));
            const double torque = 1.7 + 2 * time - 0.1 * (speed - 1) - 0.4;
            const double acceleration = (torque - damping * speed) / 0.38;
            Eigen::VectorXd derivatives(2);
            plan.CalcStateTimeDerivatives(*context, derivatives);
            ExpectNear(derivatives[1], acceleration,
                       "the arm accelerates under both elements and hinge damping");
            const auto balance = plan.CalcGeneralizedForceBalance(
                *context, Eigen::VectorXd::Constant(1, acceleration));
            ExpectNear(balance.vehicle[0], torque, "parallel elements add their torques");
            ExpectNear(balance.Residual()[0], 0.0, "the analytical acceleration balances the arm");
            const auto reactions = plan.CalcJointReactions(*context);
            ExpectNear(reactions.at(0).torque_in_world_newton_metres.z(), -damping * speed,
                       "only the hinge's own damping contributes to its axial reaction torque");
        }

        auto trial = system.CreateDefaultRuntimeContext(-2);
        plan.BeginTrialInterval(*trial);
        for (double end : {-1., 1.}) {
            const Eigen::Vector2d state(0, 0);
            system.SetTimeAndContinuousState(*trial, end, state);
            Expect(plan.ReachedDerivativeJump(*trial), "include the reached table end");
            const double spring = 0.3 + 2 * (1.2 + end) - 0.4;
            Eigen::VectorXd derivative(2);
            plan.CalcStateTimeDerivatives(*trial, derivative);
            ExpectNear(derivative[1] * 0.38, spring + (end < 0 ? 0.0 : 0.1),
                       "arrive with the left rate");
            plan.BeginTrialInterval(*trial);
            Expect(!plan.ReachedDerivativeJump(*trial), "exclude the current interval start");
            plan.CalcStateTimeDerivatives(*trial, derivative);
            ExpectNear(derivative[1] * 0.38, spring + (end < 0 ? 0.1 : 0.0),
                       "depart with the right rate");
            plan.SetStateWithHistory(*context, end, state, *trial);
            plan.CalcStateTimeDerivatives(*context, derivative);
            ExpectNear(derivative[1] * 0.38, spring + 0.1,
                       "the public endpoint keeps the interior slope after a commit");
        }
    }
}

// An arm hinged to the world about Y, with gravity along +Z. At its tip, 1 m
// from the hinge, a spring-damper and a series damper reach a world point that
// the tip coincides with; a torque couple drives the arm about the Y axis of one
// fixed body and reacts on another.
void CheckGeneralizedForceBalanceOfASupportedArm() {
    constexpr double kMass = 2.0, kMassCenter = 0.4, kInertia = 0.72;
    constexpr double kHingeDamping = 0.3, kDamping = 20.0;
    constexpr double kSeriesStiffness = 900.0, kSeriesDamping = 30.0;
    constexpr double kRate = 1.5, kAcceleration = 2.0;
    constexpr double kNominal = -3.0, kSeriesForce = 40.0, kTorque = 5.0;

    MultibodyModel model;
    RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = kMass;
    inertia.center_of_mass_in_body_frame = Eigen::Vector3d(kMassCenter, 0.0, 0.0);
    inertia.unit_inertia_moments = Eigen::Vector3d(0.2, kInertia / kMass, 0.36);
    inertia.unit_inertia_products.setZero();
    const auto arm = model.AddRigidBody("arm", inertia);
    const auto axis = model.AddRigidBody("axis", MakeInertia());
    const auto support = model.AddRigidBody("support", MakeInertia());
    orvd::multibody_runtime::FixedFramePoseParameters tip_pose;
    tip_pose.p_PoFo_P = Eigen::Vector3d::UnitX();
    const auto tip = model.AddFixedFrame("tip", arm, tip_pose);
    const auto anchor =
        model.AddFixedFrame("anchor", orvd::multibody_model::WorldFrameOwner{}, tip_pose);
    model.AddRevoluteJoint("hinge", model.world_frame(), model.body_frame(arm),
                           Eigen::Vector3d::UnitY(), kHingeDamping);
    model.AddWeldJoint("axis_weld", model.world_frame(), model.body_frame(axis));
    model.AddWeldJoint("support_weld", model.world_frame(), model.body_frame(support));
    model.SetGravityVector({0.0, 0.0, 9.81});
    model.Finalize();

    orvd::forces::VehicleForceElementCollection elements;
    elements.translational_spring_dampers.push_back(
        {"spring", {tip}, {anchor}, {{0.0, 0.0, 500.0}, {0.0, 0.0, kDamping}}});
    elements.series_spring_viscous_dampers.push_back(
        {"series", {tip}, {anchor}, orvd::forces::ForceElementAxis::kVertical,
         {kSeriesStiffness, kSeriesDamping}});
    const orvd::forces::VehicleForcePlan vehicle(model, std::move(elements));
    const orvd::forces::ActiveTorqueCouplePlan drive(model, {{"drive", "axis", "arm", "support"}});
    const SystemAssemblyDescription description(
        model, {.vehicle = &vehicle, .active_torque = &drive});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto context = system.CreateDefaultRuntimeContext(0.0);
    const auto spring = system.GetTranslationalSpringDamperIndexByName("spring");
    system.SetNominalForce(*context, spring, {0.0, 0.0, kNominal});
    const std::array torque{kTorque};
    system.SetHeldInputs(*context, {.torques_newton_metres = torque});
    const Eigen::Vector3d state(0.0, kRate, kSeriesForce);
    system.SetContinuousState(*context, state);

    // A vertical force F on the tip turns the arm by -F. The tip moves at
    // -kRate, so the anchor recedes from it at +kRate.
    const auto balance =
        plan.CalcGeneralizedForceBalance(*context, Eigen::VectorXd::Constant(1, kAcceleration));
    ExpectNear(balance.required[0],
               kInertia * kAcceleration + kMass * 9.81 * kMassCenter + kHingeDamping * kRate,
               "the model requires its inertia force, less gravity and hinge damping");
    ExpectNear(balance.vehicle[0], -(kDamping * kRate + kNominal + kSeriesForce),
               "the vehicle elements apply damping, nominal and series forces");
    ExpectNear(balance.active_torque[0], kTorque, "the couple drives the arm");
    Expect(balance.wheel_rail.isZero(0.0) && balance.wheel_rail.size() == 1 &&
               balance.tyre_road.isZero(0.0) && balance.tyre_road.size() == 1,
           "a source the system lacks applies nothing");
    ExpectNear(plan.CalcSteadyInternalStates(*context)[0], kSeriesDamping * kRate,
               "the series force settles at that of its damper");
    ExpectNear(balance.Residual()[0],
               balance.required[0] - balance.vehicle[0] - balance.active_torque[0],
               "the residual is what the sources leave missing");

    const auto residual = [&](double acceleration) {
        const Eigen::VectorXd accelerations = Eigen::VectorXd::Constant(1, acceleration);
        return plan.CalcGeneralizedForceBalance(*context, accelerations).Residual()[0];
    };
    Eigen::VectorXd derivatives(3);
    plan.CalcStateTimeDerivatives(*context, derivatives);
    Expect(std::abs(residual(derivatives[1])) < 1e-12,
           "nothing is missing for the accelerations the system actually takes");

    // At rest and undriven, the nominal force alone holds the arm against gravity.
    system.SetContinuousState(*context, Eigen::Vector3d::Zero());
    system.SetHeldInputs(*context, {.torques_newton_metres = std::array{0.0}});
    system.SetNominalForce(*context, spring, {0.0, 0.0, -kMass * 9.81 * kMassCenter});
    Expect(std::abs(residual(0.0)) < 1e-12,
           "the static imbalance vanishes under the holding nominal force");
}

void CheckStateTransferWithoutHistory() {
    Fixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto source = system.CreateDefaultRuntimeContext(0.0);
    auto destination = system.CreateDefaultRuntimeContext(1.0);
    const Eigen::Vector2d state(0.4, 2.0);
    plan.SetStateWithHistory(*destination, 3.0, state, *source);
    plan.SeedEvaluationCachesFrom(*source, *destination);
    Expect(!plan.UpdateStepHistory(*destination) &&
               destination->wheel_rail_projection_station_hints_meters().empty() &&
               destination->time_seconds() == 3.0 &&
               destination->generalized_positions()[0] == state[0] &&
               destination->generalized_velocities()[0] == state[1],
           "without history only the requested state and time are installed");
    Expect(plan.IsRecoverableTrialFailure(std::make_exception_ptr(
               orvd::multibody_constraints::ConstraintFailure("closure"))) &&
               !plan.IsRecoverableTrialFailure(std::make_exception_ptr(
                   std::invalid_argument("state"))) &&
               !plan.IsRecoverableTrialFailure(nullptr),
           "a closure failure permits a shorter trial, an invalid state does not");
}

void CheckForeignContextRefusal() {
    Fixture fixture;
    const SystemAssemblyDescription first_description(fixture.model);
    const SystemAssemblyDescription second_description(fixture.model);
    const SystemInstance first(first_description);
    const SystemInstance second(second_description);
    const CompiledSystemPlan plan(first);
    auto foreign_context = second.CreateDefaultRuntimeContext(0.0);
    auto own = first.CreateDefaultRuntimeContext(0.0);
    const Eigen::Vector2d state(0.3, 1.0);
    ExpectInvalidArgument([&] { plan.SetStateWithHistory(*own, 1.0, state, *foreign_context); },
                          "the history must come from this system");
    ExpectInvalidArgument([&] { plan.SetStateWithHistory(*foreign_context, 1.0, state, *own); },
                          "a foreign destination cannot receive a state");
    Expect(own->time_seconds() == 0.0 && foreign_context->time_seconds() == 0.0,
           "a foreign transfer changes neither time");
    Eigen::VectorXd derivatives(2);
    derivatives.setConstant(17.0);
    bool refused = false;
    try {
        plan.CalcStateTimeDerivatives(*foreign_context, derivatives);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused,
           "a compiled plan cannot evaluate another system's root context");
    Expect(derivatives == Eigen::VectorXd::Constant(2, 17.0),
           "a foreign root context is rejected before output evaluation");
}

}  // namespace

int main() {
    CheckStaticEvaluationAndStatePurity();
    CheckStateTransferWithoutHistory();
    CheckForeignContextRefusal();
    CheckJointReactionAtCurrentSpringForce();
    CheckPrescribedLoadAtCurrentTime();
    CheckJointReactionAtCurrentRevoluteSpringTorque();
    CheckStateDerivativeWithoutBodyWrenches();
    CheckGeneralizedForceBalanceOfASupportedArm();
    if (failure_count != 0) {
        std::printf("%d compiled system plan checks failed\n", failure_count);
        return 1;
    }
    std::printf("compiled system evaluation plan verified\n");
    return 0;
}
