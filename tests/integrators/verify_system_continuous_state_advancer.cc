#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_assembly_description.h"

#include "system_continuous_state_backend.h"
#include "system_integration_test_configuration.h"

namespace {

using orvd::integrators::ContinuousStateErrorTolerances;
using orvd::integrators::NoCallTimeAppliedForces;
using orvd::integrators::SystemContinuousStateAdvancer;
using orvd::integrators::internal::SystemContinuousStateBackend;
using orvd::integrators::SystemIntegrationConfiguration;
using orvd::integrators::test::OdeMethod;
using orvd::integrators::test::MethodIdentifier;
using orvd::integrators::test::TestIntegrationMethod;
using orvd::multibody_model::JointHandle;
using orvd::multibody_model::MultibodyModel;
using orvd::multibody_runtime::RigidBodyInertiaParameters;
using orvd::system_assembly::CompiledSystemPlan;
using orvd::system_assembly::SystemAssemblyDescription;
using orvd::system_assembly::SystemInstance;
using orvd::system_assembly::SystemRuntimeContext;

template <typename SystemArgument, typename PlanArgument>
concept CanMakeSystemContinuousStateAdvancer = requires(
    SystemRuntimeContext& accepted_context,
    ContinuousStateErrorTolerances tolerances) {
    SystemContinuousStateAdvancer(
        std::declval<SystemArgument>(), std::declval<PlanArgument>(),
        accepted_context, SystemIntegrationConfiguration{orvd::integrators::Radau5Configuration{std::move(tolerances)}},
        NoCallTimeAppliedForces{});
};

static_assert(CanMakeSystemContinuousStateAdvancer<
              const SystemInstance&, const CompiledSystemPlan&>);
static_assert(CanMakeSystemContinuousStateAdvancer<
              SystemInstance&, CompiledSystemPlan&>);
static_assert(!CanMakeSystemContinuousStateAdvancer<
              SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanMakeSystemContinuousStateAdvancer<
              const SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanMakeSystemContinuousStateAdvancer<
              const SystemInstance&, CompiledSystemPlan&&>);
static_assert(!CanMakeSystemContinuousStateAdvancer<
              const SystemInstance&, const CompiledSystemPlan&&>);

template <typename SystemArgument, typename PlanArgument>
concept CanConstructSystemContinuousStateBackend = requires(
    SystemRuntimeContext& candidate_context,
    const SystemRuntimeContext& accepted_context,
    const Eigen::VectorXd& initial_continuous_state,
    ContinuousStateErrorTolerances tolerances) {
    SystemContinuousStateBackend(
        orvd::integrators::Radau5Configuration{std::move(tolerances)},
        std::declval<SystemArgument>(), std::declval<PlanArgument>(),
        candidate_context, accepted_context, initial_continuous_state,
        NoCallTimeAppliedForces{});
};

static_assert(CanConstructSystemContinuousStateBackend<
              SystemInstance&, CompiledSystemPlan&>);
static_assert(CanConstructSystemContinuousStateBackend<
              SystemInstance&, const CompiledSystemPlan&>);
static_assert(CanConstructSystemContinuousStateBackend<
              const SystemInstance&, CompiledSystemPlan&>);
static_assert(CanConstructSystemContinuousStateBackend<
              const SystemInstance&, const CompiledSystemPlan&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&&, CompiledSystemPlan&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&&, CompiledSystemPlan&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&, CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&, const CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&, CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&, const CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&&, CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              SystemInstance&&, const CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&&, CompiledSystemPlan&&>);
static_assert(!CanConstructSystemContinuousStateBackend<
              const SystemInstance&&, const CompiledSystemPlan&&>);

int failure_count = 0;

void Expect(bool condition, const char* description) {
    if (!condition) {
        std::printf("FAIL %s\n", description);
        ++failure_count;
    }
}

bool Near(double measured, double expected) {
    return std::abs(measured - expected) <=
           1.0e-8 * std::max({1.0, std::abs(measured), std::abs(expected)});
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

template <typename Function>
void ExpectLogicErrorContaining(Function&& function, std::string_view fragment,
                                const char* description) {
    bool refused = false;
    try {
        function();
    } catch (const std::invalid_argument&) {
        refused = false;
    } catch (const std::logic_error& error) {
        refused = std::string_view(error.what()).find(fragment) !=
                  std::string_view::npos;
    }
    Expect(refused, description);
}

template <typename Function>
void ExpectExceptionContaining(Function&& function, std::string_view fragment,
                               const char* description) {
    bool refused = false;
    try {
        function();
    } catch (const std::exception& error) {
        refused = std::string_view(error.what()).find(fragment) !=
                  std::string_view::npos;
    }
    Expect(refused, description);
}

RigidBodyInertiaParameters MakeInertia(double mass, double unit_izz) {
    RigidBodyInertiaParameters inertia;
    inertia.mass_kilograms = mass;
    inertia.center_of_mass_in_body_frame.setZero();
    inertia.unit_inertia_moments =
        Eigen::Vector3d(unit_izz, unit_izz, unit_izz);
    inertia.unit_inertia_products.setZero();
    return inertia;
}

ContinuousStateErrorTolerances MakeTolerances(int state_size) {
    return ContinuousStateErrorTolerances(
        1.0e-12, Eigen::VectorXd::Constant(state_size, 1.0e-14));
}

std::unique_ptr<SystemContinuousStateAdvancer> MakeSystemAdvancer(
    TestIntegrationMethod recipe,
    const SystemInstance& system,
    const CompiledSystemPlan& plan,
    orvd::system_assembly::SystemRuntimeContext& accepted_context,
    ContinuousStateErrorTolerances tolerances) {
    return std::make_unique<SystemContinuousStateAdvancer>(
        system, plan, accepted_context, SystemIntegrationConfiguration{OdeMethod(recipe, std::move(tolerances))},
        NoCallTimeAppliedForces{});
}

struct DampedRotorFixture {
    static constexpr double kMass = 2.0;
    static constexpr double kUnitIzz = 0.5;
    static constexpr double kInitialDamping = 0.4;

    MultibodyModel model;
    JointHandle joint;

    DampedRotorFixture() {
        const auto body =
            model.AddRigidBody("rotor", MakeInertia(kMass, kUnitIzz));
        joint = model.AddRevoluteJoint(
            "bearing", model.world_frame(), model.body_frame(body),
            Eigen::Vector3d::UnitZ(), kInitialDamping);
        model.SetGravityVector(Eigen::Vector3d::Zero());
        model.Finalize();
    }
};

struct AngleDrivenPendulum {
    static constexpr double length = 0.8;
    static constexpr double mass = 2.0;
    static constexpr double unit_inertia_at_center = 0.1;
    MultibodyModel model;
    orvd::multibody_model::RigidBodyHandle body;

    AngleDrivenPendulum(const Eigen::Vector3d& input_axis, double gravity) {
        body = model.AddRigidBody("pendulum", MakeInertia(mass, unit_inertia_at_center));
        const auto parent = model.AddAngleDrivenFrame(
            "mount", model.world_frame(), {}, input_axis, "inclination");
        orvd::multibody_runtime::FixedFramePoseParameters pin_pose;
        pin_pose.p_PoFo_P.z() = length;
        const auto pin = model.AddFixedFrame("pin", body, pin_pose);
        model.AddRevoluteJoint("hinge", parent, pin, Eigen::Vector3d::UnitY(), 0.0);
        model.SetGravityVector({0.0, 0.0, -gravity});
        model.Finalize();
    }
};

void CheckHeldAngleAcrossAcceptedBoundary(TestIntegrationMethod recipe) {
    AngleDrivenPendulum pendulum(Eigen::Vector3d::UnitZ(), 0.0);
    const SystemAssemblyDescription description(pendulum.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto accepted = system.CreateDefaultRuntimeContext(0.0);
    auto sample = system.CreateDefaultRuntimeContext(0.0);
    constexpr double theta0 = 0.42, omega = 0.7;
    const std::array first_angle{0.63}, second_angle{-0.35};
    system.SetContinuousState(*accepted, Eigen::Vector2d(theta0, omega));
    system.SetHeldInputs(*accepted, {.angles_radians = first_angle});
    auto advancer = MakeSystemAdvancer(recipe, system, plan, *accepted, MakeTolerances(2));

    const auto check_interval = [&](double alpha, const std::array<double, 3>& times) {
        const auto states = advancer->AdvanceToWithDenseStateSamples(times.back(), times);
        system.CopyContextLocalData(*accepted, *sample);
        const auto component_view = system.GetMultibodyComponentView(*sample, system.multibody_component());
        const auto& context = component_view.context();
        for (int i = 0; i < 3; ++i) {
            system.SetTimeAndContinuousState(*sample, times[i], states.col(i));
            const double theta = theta0 + omega * times[i];
            const double length = pendulum.length;
            const Eigen::Vector3d position =
                -length * Eigen::Vector3d(std::cos(alpha) * std::sin(theta),
                                          std::sin(alpha) * std::sin(theta), std::cos(theta));
            const Eigen::Vector3d velocity =
                -length * omega * Eigen::Vector3d(std::cos(alpha) * std::cos(theta),
                                                  std::sin(alpha) * std::cos(theta), -std::sin(theta));
            const auto actual_position = pendulum.model.CalcPoseInWorld(context, pendulum.body).translation();
            const auto actual_velocity = pendulum.model
                .CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(context, pendulum.body)
                .translational_velocity_at_frame_origin_meters_per_second();
            for (int component = 0; component < 3; ++component) {
                Expect(std::abs(actual_position[component] - position[component]) <=
                           1e-8 * std::abs(position[component]),
                       "pendulum position follows the angle for this interval");
                Expect(std::abs(actual_velocity[component] - velocity[component]) <=
                           1e-8 * std::abs(velocity[component]),
                       "pendulum velocity follows the angle for this interval");
            }
        }
    };
    check_interval(first_angle[0], {0.0, 0.03, 0.08});
    system.SetHeldInputs(*accepted, {.angles_radians = second_angle});
    advancer->SynchronizeAfterAcceptedContextChange();
    check_interval(second_angle[0], {0.08, 0.12, 0.16});
}

void CheckHeldAngleInGravityTorque() {
    constexpr double gravity = 9.81;
    AngleDrivenPendulum pendulum(Eigen::Vector3d::UnitY(), gravity);
    const SystemAssemblyDescription description(pendulum.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto accepted = system.CreateDefaultRuntimeContext(0.0);
    auto trial = system.CreateDefaultRuntimeContext(0.0);
    orvd::integrators::SystemRhsBridge rhs(system, plan, *trial, NoCallTimeAppliedForces{});
    const Eigen::Vector2d state(0.42, 0.7);
    system.SetContinuousState(*accepted, state);
    for (const double alpha : {0.63, -0.75}) {
        system.SetHeldInputs(*accepted, {.angles_radians = std::array{alpha}});
        rhs.SynchronizeContextLocalDataFrom(*accepted);
        Eigen::Vector2d derivative;
        rhs.CalcTimeDerivatives(0.0, state, derivative);
        const double inertia_at_pin = pendulum.mass *
            (pendulum.unit_inertia_at_center + pendulum.length * pendulum.length);
        const double acceleration =
            -pendulum.mass * gravity * pendulum.length * std::sin(alpha + state[0]) / inertia_at_pin;
        Expect(std::abs(derivative[1] - acceleration) <= 1e-8 * std::abs(acceleration),
               "a new frame angle changes the gravity moment about the pin");
    }
}

void CheckSystemIntegrationRecipeIdentity() {
    DampedRotorFixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);

    auto public_context = system.CreateDefaultRuntimeContext(0.0);
    auto fifth_order_context = system.CreateDefaultRuntimeContext(0.0);
    auto radau5_context = system.CreateDefaultRuntimeContext(0.0);
    const Eigen::Vector2d initial_state(0.2, 1.4);
    system.SetContinuousState(*public_context, initial_state);
    system.SetContinuousState(*fifth_order_context, initial_state);
    system.SetContinuousState(*radau5_context, initial_state);

    SystemContinuousStateAdvancer public_advancer(
        system, plan, *public_context, SystemIntegrationConfiguration{orvd::integrators::CvodeBdf2Configuration{MakeTolerances(2)}},
        NoCallTimeAppliedForces{});
    std::unique_ptr<SystemContinuousStateAdvancer> fifth_order_advancer =
        std::make_unique<SystemContinuousStateAdvancer>(
            system, plan, *fifth_order_context, SystemIntegrationConfiguration{orvd::integrators::CvodeBdf5Configuration{MakeTolerances(2)}},
            NoCallTimeAppliedForces{});
    radau5_context->SetCoreCount(1);
    std::unique_ptr<SystemContinuousStateAdvancer> radau5_advancer =
        std::make_unique<SystemContinuousStateAdvancer>(
            system, plan, *radau5_context, SystemIntegrationConfiguration{orvd::integrators::Radau5Configuration{MakeTolerances(2)}},
            NoCallTimeAppliedForces{});
    Expect((public_advancer).method_identifier() == MethodIdentifier(TestIntegrationMethod::kCvodeBdf2),
           "the explicit public configuration constructs CVODE BDF2");
    Expect((*fifth_order_advancer).method_identifier() == MethodIdentifier(TestIntegrationMethod::kCvodeBdf5),
           "the public configuration constructs the CVODE BDF5 backend");
    Expect((*radau5_advancer).method_identifier() == MethodIdentifier(TestIntegrationMethod::kRadau5),
           "the public configuration constructs the Radau5 backend");

    constexpr double kTargetTime = 4.0;
    public_advancer.AdvanceTo(kTargetTime);
    fifth_order_advancer->AdvanceTo(kTargetTime);
    radau5_advancer->AdvanceTo(kTargetTime);
    Eigen::VectorXd public_state(2);
    Eigen::VectorXd fifth_order_state(2);
    Eigen::VectorXd radau5_state(2);
    system.CopyContinuousState(*public_context, public_state);
    system.CopyContinuousState(*fifth_order_context, fifth_order_state);
    system.CopyContinuousState(*radau5_context, radau5_state);
    constexpr double kInertia =
        DampedRotorFixture::kMass * DampedRotorFixture::kUnitIzz;
    const double rate = DampedRotorFixture::kInitialDamping / kInertia;
    const double expected_velocity =
        initial_state[1] * std::exp(-rate * kTargetTime);
    const double expected_position =
        initial_state[0] +
        initial_state[1] * (1.0 - std::exp(-rate * kTargetTime)) / rate;
    Expect(public_context->time_seconds() == kTargetTime &&
               fifth_order_context->time_seconds() == kTargetTime &&
               radau5_context->time_seconds() == kTargetTime &&
               Near(public_state[0], expected_position) &&
               Near(public_state[1], expected_velocity) &&
               Near(fifth_order_state[0], expected_position) &&
               Near(fifth_order_state[1], expected_velocity) &&
               Near(radau5_state[0], expected_position) &&
               Near(radau5_state[1], expected_velocity),
           "the real CVODE and Radau5 system recipes commit the analytic "
           "damped-rotor endpoint");
    Expect(radau5_advancer->integration_statistics()
                   .requested_dense_finite_difference_jacobian_worker_count ==
               1,
           "the first Radau5 system recipe uses the admitted serial dense "
           "Jacobian");
}

void CheckAtomicAcceptedTimeAndState() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("free", MakeInertia(2.0, 0.4));
    model.DeclareFreeBody(body);
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    const SystemAssemblyDescription description(model);
    const SystemInstance system(description);

    constexpr double kInitialTime = 1.25;
    auto context = system.CreateDefaultRuntimeContext(kInitialTime);
    Eigen::VectorXd accepted(system.continuous_state_size());
    system.CopyContinuousState(*context, accepted);

    Eigen::VectorXd invalid = accepted;
    const auto q_range = model.GetFreeBodyPositionRange(body);
    invalid.segment(q_range.start(), 4).setZero();
    invalid.tail(model.num_generalized_velocities()).setConstant(3.0);
    ExpectInvalidArgument(
        [&] { system.SetTimeAndContinuousState(*context, 2.0, invalid); },
        "an invalid complete state is refused by the accepted transaction");
    Eigen::VectorXd observed(system.continuous_state_size());
    system.CopyContinuousState(*context, observed);
    Expect(context->time_seconds() == kInitialTime && observed == accepted,
           "a refused state leaves accepted time, q and v unchanged");

    Eigen::VectorXd late_invalid = accepted;
    late_invalid[q_range.start() + 4] += 0.75;
    late_invalid[late_invalid.size() - 1] =
        std::numeric_limits<double>::quiet_NaN();
    ExpectInvalidArgument(
        [&] {
            system.SetTimeAndContinuousState(*context, 2.5, late_invalid);
        },
        "a late velocity failure is refused before changed q is committed");
    system.CopyContinuousState(*context, observed);
    Expect(context->time_seconds() == kInitialTime && observed == accepted,
           "a late state refusal preserves the whole accepted transaction");

    Eigen::VectorXd valid_but_different = accepted;
    valid_but_different[q_range.start() + 4] += 1.25;
    valid_but_different.tail(model.num_generalized_velocities())
        .setConstant(-2.0);
    ExpectInvalidArgument(
        [&] {
            system.SetTimeAndContinuousState(
                *context, std::numeric_limits<double>::quiet_NaN(),
                valid_but_different);
        },
        "a non-finite accepted time is refused before the state is written");
    system.CopyContinuousState(*context, observed);
    Expect(context->time_seconds() == kInitialTime && observed == accepted,
           "a refused time also leaves the accepted transaction unchanged");

    ExpectInvalidArgument(
        [&] {
            (void)system.CreateDefaultRuntimeContext(
                std::numeric_limits<double>::infinity());
        },
        "a runtime context requires a finite initial time");
}

void CheckCommitAndDampingSynchronization(
    TestIntegrationMethod recipe) {
    DampedRotorFixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);

    constexpr double kInitialTime = 0.3;
    auto accepted = system.CreateDefaultRuntimeContext(kInitialTime);
    auto untouched = system.CreateDefaultRuntimeContext(kInitialTime);
    Eigen::Vector2d initial;
    initial << 0.2, 1.4;
    system.SetContinuousState(*accepted, initial);
    system.SetContinuousState(*untouched, initial);
    constexpr double kInitialAcceptedDamping = 0.9;
    auto accepted_component = system.GetMultibodyComponentView(
        *accepted, system.multibody_component());
    fixture.model.SetRevoluteJointDampingCoefficient(
        &accepted_component.context(), fixture.joint,
        kInitialAcceptedDamping);

    auto advancer =
        MakeSystemAdvancer(recipe, system, plan, *accepted,
                           MakeTolerances(2));
    Expect(advancer->integration_statistics().successful_internal_step_count ==
               0,
           "a new system advancer reports no successful internal work");
    advancer->AdvanceTo(kInitialTime);
    Eigen::VectorXd observed(2);
    system.CopyContinuousState(*accepted, observed);
    Expect(accepted->time_seconds() == kInitialTime && observed == initial,
           "a same-time system advance is a complete no-op");

    constexpr double kFirstTarget = 0.55;
    constexpr double kInertia =
        DampedRotorFixture::kMass * DampedRotorFixture::kUnitIzz;
    const double first_rate = kInitialAcceptedDamping / kInertia;
    const double first_dt = kFirstTarget - kInitialTime;
    const double expected_v1 = initial[1] * std::exp(-first_rate * first_dt);
    const double expected_q1 =
        initial[0] + initial[1] * (1.0 - std::exp(-first_rate * first_dt)) /
                         first_rate;
    advancer->AdvanceTo(kFirstTarget);
    system.CopyContinuousState(*accepted, observed);
    Expect(accepted->time_seconds() == kFirstTarget,
           "a successful public advance commits the target time");
    Expect(Near(observed[0], expected_q1) && Near(observed[1], expected_v1),
           "the accepted endpoint follows the damped-rotor analytic solution");

    constexpr double kNewDamping = 1.6;
    Eigen::Vector2d externally_stated;
    externally_stated << observed[0] + 0.05, observed[1] * 0.75;
    system.SetContinuousState(*accepted, externally_stated);
    fixture.model.SetRevoluteJointDampingCoefficient(
        &accepted_component.context(), fixture.joint, kNewDamping);
    advancer->SynchronizeAfterAcceptedContextChange();

    constexpr double kSecondTarget = 0.8;
    const double second_rate = kNewDamping / kInertia;
    const double second_dt = kSecondTarget - kFirstTarget;
    const double expected_v2 =
        externally_stated[1] * std::exp(-second_rate * second_dt);
    const double expected_q2 =
        externally_stated[0] +
        externally_stated[1] *
            (1.0 - std::exp(-second_rate * second_dt)) / second_rate;
    advancer->AdvanceTo(kSecondTarget);
    system.CopyContinuousState(*accepted, observed);
    const bool synchronized_damping_applied =
        accepted->time_seconds() == kSecondTarget &&
        Near(observed[0], expected_q2) && Near(observed[1], expected_v2);
    if (!synchronized_damping_applied) {
        std::printf(
            "damping synchronization measured q=% .17g v=% .17g, expected "
            "q=% .17g v=% .17g\n",
            observed[0], observed[1], expected_q2, expected_v2);
    }
    Expect(synchronized_damping_applied,
           "explicit synchronization uses the new accepted state and damping");

    Eigen::VectorXd untouched_state(2);
    system.CopyContinuousState(*untouched, untouched_state);
    Expect(untouched->time_seconds() == kInitialTime &&
               untouched_state == initial,
           "advancing and synchronizing one context leaves another untouched");
    auto untouched_component = system.GetMultibodyComponentView(
        *untouched, system.multibody_component());
    Eigen::VectorXd damping_force(1);
    fixture.model.CalcJointDampingAppliedGeneralizedForces(
        untouched_component.context(), damping_force);
    Expect(Near(damping_force[0],
                -DampedRotorFixture::kInitialDamping * initial[1]),
           "the other context retains its original damping parameter");
}

void CheckHeldTorqueTicks() {
    using orvd::integrators::BdfJacobianIncrementRule;
    using orvd::integrators::CvodeBdf2Configuration;
    using orvd::integrators::EffectiveBdfSettings;
    using orvd::integrators::HeldTorqueControlTick;
    MultibodyModel model;
    const auto rotor = model.AddRigidBody("rotor", MakeInertia(1, 1));
    const auto parent = model.world_frame(), child = model.body_frame(rotor);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitY();
    const auto hinge = model.AddRevoluteJoint("hinge", parent, child, axis, 0.0);
    for (const auto* name : {"axis", "reaction"}) {
        const auto body = model.AddRigidBody(name, MakeInertia(1, 1));
        model.AddWeldJoint(std::string("fixed_") + name, parent, model.body_frame(body));
    }
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    const orvd::forces::ActiveTorqueCouplePlan torque(
        model, {{"drive", "axis", "rotor", "reaction"}});
    const orvd::forces::TimeCurve angle{
        orvd::forces::TimeInterpolation::kNaturalCubic, {{1.0, 0.0}, {2.0, 1.0}}};
    orvd::forces::VehicleForceElementCollection elements;
    elements.revolute_spring_dampers.push_back(
        {"damper", {parent}, {child}, hinge, axis, {0.0, 1.0, angle, 0.0}});
    const orvd::forces::VehicleForcePlan forces(model, std::move(elements));
    const SystemAssemblyDescription description(model, {.vehicle = &forces, .active_torque = &torque});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    const auto run = [&](int workers, BdfJacobianIncrementRule rule, int limit) {
        auto state = system.CreateDefaultRuntimeContext(0);
        state->SetCoreCount(workers);
        const SystemIntegrationConfiguration config{CvodeBdf2Configuration{MakeTolerances(2), rule, limit}};
        SystemContinuousStateAdvancer advancer(system, plan, *state, config, NoCallTimeAppliedForces{});
        Expect(std::get<EffectiveBdfSettings>(advancer.effective_settings().method)
                       .maximum_jacobian_reuse_control_ticks == limit,
               "the BDF2 control tick limit is reported");
        const auto sync = [&] { advancer.SynchronizeAfterAcceptedContextChange(HeldTorqueControlTick{}); };
        const auto advance = [&](double end, bool borrowed) {
            advancer.AdvanceTo(end);
            const auto s = advancer.integration_statistics();
            Expect(s.jacobian_evaluation_count > 0 &&
                       s.previous_tick_jacobian_reuse_count == (borrowed ? 1u : 0u) &&
                       s.linear_solver_right_hand_side_evaluation_count ==
                           2 * (s.jacobian_evaluation_count - s.previous_tick_jacobian_reuse_count),
                   "only a new rotor Jacobian evaluates two columns");
            Expect((s.peak_jacobian_worker_count != 0) ==
                       (s.linear_solver_right_hand_side_evaluation_count != 0),
                   "borrowing alone does not start a worker team");
        };
        sync();
        advance(.125, false);
        sync();
        advance(.25, limit == 1);
        sync();
        advance(.375, false);  // No fresh J in the preceding stationary tick.
        advancer.SynchronizeAfterAcceptedContextChange();
        advance(.5, false);
        auto component = system.GetMultibodyComponentView(*state, system.multibody_component());
        model.SetRevoluteJointDampingCoefficient(&component.context(), hinge, 1.0);
        sync();
        advance(.625, false);  // Same state and damping torque, different derivative.
        sync();
        sync();
        advance(.75, false);
        system.SetHeldInputs(*state, {.torques_newton_metres = std::array{1.0}});
        sync();
        advance(.875, limit == 1);
        Eigen::Vector2d y;
        system.CopyContinuousState(*state, y);
        const double omega = (1 - std::exp(-.25)) / 2;
        Expect(Near(y[0], (.125 - omega) / 2) && Near(y[1], omega),
               "a unit torque drives the unit rotor against both dampers");
        system.SetContinuousState(*state, Eigen::Vector2d::Zero());
        sync();
        advance(1.0, false);
        sync();
        advance(1.125, false);  // The command rate changed at t = 1.
        ExpectExceptionContaining([&] {
            (void)advancer.AdvanceToWithDenseStateSamples(1.25, std::array{1.125, 1.25},
                [](double) { throw std::runtime_error("stop the advance"); });
        }, "stop the advance", "the step callback aborts the tick");
        Expect(state->time_seconds() == 1.125, "a failed tick retains the public endpoint");
        sync();
        advance(1.25, false);
        system.CopyContinuousState(*state, y);
        return y;
    };
    for (int invalid : {-1, 2})
        ExpectInvalidArgument([&] { run(1, BdfJacobianIncrementRule::kCvode, invalid); },
                              "BDF2 accepts only zero or one control tick");
    run(1, BdfJacobianIncrementRule::kCvode, 0);
    for (auto rule : {BdfJacobianIncrementRule::kCvode, BdfJacobianIncrementRule::kToleranceRatio})
        Expect(run(1, rule, 1) == run(2, rule, 1), "worker count does not change the rotor state");
}

void CheckTwoCommandGrids(TestIntegrationMethod recipe) {
    MultibodyModel model;
    const auto body = model.AddRigidBody("rotor", MakeInertia(1.0, 1.0));
    const auto parent = model.world_frame(), child = model.body_frame(body);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    const auto hinge = model.AddRevoluteJoint("hinge", parent, child, axis, 0.0);
    model.Finalize();
    // The two tables give angle t and torque 4t, so q'' = 4t + 2(1 - q') and q = t^2.
    using orvd::forces::TimeCurve;
    using orvd::forces::TimeInterpolation;
    const TimeCurve angle{TimeInterpolation::kNaturalCubic, {{-.25, -.25}, {.5, .5}, {1.25, 1.25}}};
    const TimeCurve torque{TimeInterpolation::kNaturalCubic,
                           {{-.125, -.5}, {.375, 1.5}, {.875, 3.5}, {1.375, 5.5}}};
    orvd::forces::VehicleForceElementCollection elements;
    elements.revolute_spring_dampers.push_back(
        {"drive", {parent}, {child}, hinge, axis, {0.0, 2.0, angle, torque}});
    const orvd::forces::VehicleForcePlan forces(model, std::move(elements));
    const SystemAssemblyDescription description(model, {.vehicle = &forces});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto state = system.CreateDefaultRuntimeContext(0);
    auto advance = MakeSystemAdvancer(recipe, system, plan, *state, MakeTolerances(2));
    std::vector<double> ends;
    for (int start : {0, 400, 800}) {
        std::vector<double> times;
        for (int ms = start; ms <= std::min(start + 400, 1000); ++ms)
            times.push_back(ms / 1000.0);
        const auto y = advance->AdvanceToWithDenseStateSamples(
            times.back(), times, [&](double t) { ends.push_back(t); });
        for (std::size_t i = 0; i < times.size(); ++i)
            Expect(Near(y(0, i), times[i] * times[i]) && Near(y(1, i), 2 * times[i]),
                   "both commands contribute to the dense state across continuation boundaries");
    }
    for (int ms : {125, 375, 500, 625, 875})
        Expect(std::ranges::count(ends, ms * 1000000 * 1e-9) == 1,
               "the two time grids share some stops and retain the others");
}

void CheckUnchangedPublicTarget(TestIntegrationMethod recipe) {
    DampedRotorFixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    const auto run = [&](std::span<const double> samples) {
        auto state = system.CreateDefaultRuntimeContext(0.0);
        auto advancer = MakeSystemAdvancer(recipe, system, plan, *state, MakeTolerances(2));
        std::vector<double> steps;
        advancer->AdvanceTo(0.0);
        const auto result = advancer->AdvanceToWithDenseStateSamples(
            samples.back(), samples, [&](double t) { steps.push_back(t); });
        Expect(steps.back() == samples.back() && state->time_seconds() == samples.back(),
               "the last step must reach the exact public target");
        return steps;
    };
    constexpr double end = 3 * 0.01;
    Expect(run(std::array{0., end}) == run(std::array{0., 0.0123, end}),
           "dense output times must not become internal stops");
}

void CheckDenseStateSamplingTransaction(
    TestIntegrationMethod recipe) {
    DampedRotorFixture fixture;
    const SystemAssemblyDescription description(fixture.model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);

    constexpr double kInitialTime = 0.3;
    auto accepted = system.CreateDefaultRuntimeContext(kInitialTime);
    Eigen::Vector2d initial;
    initial << 0.2, 1.4;
    system.SetContinuousState(*accepted, initial);
    auto advancer =
        MakeSystemAdvancer(recipe, system, plan, *accepted,
                           MakeTolerances(2));

    const std::array same_time{kInitialTime};
    double last_step_time = kInitialTime;
    std::size_t reported_steps = 0;
    const auto observe_step = [&](double time_seconds) {
        Expect(time_seconds > last_step_time && accepted->time_seconds() == kInitialTime,
               "internal progress advances while the public context remains at entry");
        last_step_time = time_seconds;
        ++reported_steps;
    };
    const Eigen::MatrixXd same_time_samples =
        advancer->AdvanceToWithDenseStateSamples(kInitialTime, same_time, observe_step);
    Expect(same_time_samples.rows() == 2 && same_time_samples.cols() == 1 &&
               same_time_samples.col(0) == initial,
           "a one-column same-time sample copies the accepted state exactly");

    const std::array<double, 2> wrong_first{kInitialTime + 0.01, 0.55};
    const std::array<double, 4> repeated{kInitialTime, 0.4, 0.4, 0.55};
    const std::array<double, 2> wrong_last{kInitialTime, 0.54};
    ExpectInvalidArgument(
        [&] {
            (void)advancer->AdvanceToWithDenseStateSamples(
                0.55, std::span<const double>{});
        },
        "a dense request requires at least one sample time");
    ExpectInvalidArgument(
        [&] {
            (void)advancer->AdvanceToWithDenseStateSamples(0.55, wrong_first);
        },
        "the first dense sample must identify the accepted time");
    ExpectInvalidArgument(
        [&] {
            (void)advancer->AdvanceToWithDenseStateSamples(0.55, repeated);
        },
        "dense sample times must be strictly increasing");
    ExpectInvalidArgument(
        [&] {
            (void)advancer->AdvanceToWithDenseStateSamples(0.55, wrong_last);
        },
        "the last dense sample must identify the target time");

    const std::array<double, 5> times{kInitialTime, 0.35, 0.4, 0.475,
                                      0.55};
    const Eigen::MatrixXd samples =
        advancer->AdvanceToWithDenseStateSamples(times.back(), times, observe_step);
    const auto integration_statistics = advancer->integration_statistics();
    Expect(reported_steps == integration_statistics.successful_internal_step_count &&
               last_step_time == times.back(),
           "each accepted internal step reports its endpoint through the terminal time");
    Expect(integration_statistics.successful_internal_step_count > 0 &&
               integration_statistics.right_hand_side_evaluation_count > 0,
           "the system advancer exposes its backend work after one public advance");
    Eigen::VectorXd final_state(2);
    system.CopyContinuousState(*accepted, final_state);
    Expect(samples.rows() == 2 && samples.cols() == 5 && samples.allFinite(),
           "one real public advance returns the complete finite dense batch");
    Expect(samples.col(0) == initial && samples.col(4) == final_state &&
               accepted->time_seconds() == times.back(),
           "the dense batch and accepted endpoint share exact boundary states");

    constexpr double kInertia =
        DampedRotorFixture::kMass * DampedRotorFixture::kUnitIzz;
    const double rate = DampedRotorFixture::kInitialDamping / kInertia;
    for (Eigen::Index column = 0; column < samples.cols(); ++column) {
        const double dt = times[static_cast<std::size_t>(column)] - kInitialTime;
        const double expected_velocity = initial[1] * std::exp(-rate * dt);
        const double expected_position =
            initial[0] + initial[1] * (1.0 - std::exp(-rate * dt)) / rate;
        Expect(Near(samples(0, column), expected_position) &&
                   Near(samples(1, column), expected_velocity),
               "each dense column follows the damped-rotor analytic state");
    }
}

void CheckRealForcePlanAndNominalForceSynchronization(
    TestIntegrationMethod recipe) {
    constexpr double kSliderMass = 2.0;
    constexpr double kSeriesStiffness = 8.0;
    constexpr double kSeriesDamping = 2.0;
    constexpr double kInitialSeriesForce = 120.0;

    MultibodyModel model;
    const auto anchor =
        model.AddRigidBody("force_anchor", MakeInertia(1.0, 1.0));
    const auto series_anchor =
        model.AddRigidBody("series_anchor", MakeInertia(1.0, 1.0));
    const auto slider =
        model.AddRigidBody("force_slider", MakeInertia(kSliderMass, 1.0));
    model.AddWeldJoint("force_anchor_weld", model.world_frame(),
                       model.body_frame(anchor));
    model.AddWeldJoint("series_anchor_weld", model.world_frame(),
                       model.body_frame(series_anchor));
    model.AddPrismaticJoint("slider_joint", model.body_frame(anchor),
                            model.body_frame(slider),
                            Eigen::Vector3d::UnitX(), 0.0);
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();

    orvd::forces::VehicleForceElementCollection force_elements;
    force_elements.translational_spring_dampers = {
        orvd::forces::TranslationalSpringDamper{
            "nominal_driver",
            orvd::forces::ForceElementEnd{model.body_frame(anchor)},
            orvd::forces::ForceElementEnd{model.body_frame(slider)},
            Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()}};
    force_elements.series_spring_viscous_dampers = {
        orvd::forces::SeriesSpringViscousDamper{
            "series_decay",
            orvd::forces::ForceElementEnd{model.body_frame(anchor)},
            orvd::forces::ForceElementEnd{model.body_frame(series_anchor)},
            orvd::forces::ForceElementAxis::kLongitudinal, kSeriesStiffness,
            kSeriesDamping}};
    orvd::forces::VehicleForcePlan force_plan(model,
                                               std::move(force_elements));
    const SystemAssemblyDescription description(model, {.vehicle = &force_plan});
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto accepted = system.CreateDefaultRuntimeContext(0.0);
    const auto nominal_slot =
        system.GetTranslationalSpringDamperIndexByName("nominal_driver");
    const auto series_range = system.series_spring_damper_force_state_range(
        system.GetSeriesSpringViscousDamperIndexByName("series_decay"));

    Eigen::Vector3d state;
    state << 0.25, 0.4, kInitialSeriesForce;
    system.SetContinuousState(*accepted, state);
    constexpr double kFirstNominalForce = 6.0;
    system.SetNominalForce(
        *accepted, nominal_slot,
        Eigen::Vector3d(kFirstNominalForce, 0.0, 0.0));

    Eigen::VectorXd absolute_tolerances(3);
    absolute_tolerances << 1.0e-12, 1.0e-12, 1.0e-7;
    auto advancer = MakeSystemAdvancer(
        recipe, system, plan, *accepted,
        ContinuousStateErrorTolerances(1.0e-11, absolute_tolerances));

    constexpr double kFirstTarget = 0.2;
    const double first_acceleration = -kFirstNominalForce / kSliderMass;
    const double expected_q1 =
        state[0] + state[1] * kFirstTarget +
        0.5 * first_acceleration * kFirstTarget * kFirstTarget;
    const double expected_v1 = state[1] + first_acceleration * kFirstTarget;
    const double expected_z1 =
        kInitialSeriesForce *
        std::exp(-(kSeriesStiffness / kSeriesDamping) * kFirstTarget);
    advancer->AdvanceTo(kFirstTarget);
    Eigen::VectorXd observed(3);
    system.CopyContinuousState(*accepted, observed);
    const bool first_segment_matches =
        Near(observed[0], expected_q1) && Near(observed[1], expected_v1) &&
        std::abs(observed[series_range.start()] - expected_z1) <=
            1.0e-5 * std::max(1.0, std::abs(expected_z1));
    if (!first_segment_matches) {
        std::printf("force-plan first segment measured [% .17g, % .17g, "
                    "% .17g], expected [% .17g, % .17g, % .17g]\n",
                    observed[0], observed[1], observed[series_range.start()],
                    expected_q1, expected_v1, expected_z1);
    }
    Expect(first_segment_matches,
           "the real force plan and RHS bridge reproduce constant "
           "nominal-force acceleration and the Maxwell exponential state");

    constexpr double kRestartedSeriesForce = -75.0;
    Eigen::VectorXd restarted_state = observed;
    restarted_state[series_range.start()] = kRestartedSeriesForce;
    system.SetContinuousState(*accepted, restarted_state);
    constexpr double kSecondNominalForce = -4.0;
    system.SetNominalForce(
        *accepted, nominal_slot,
        Eigen::Vector3d(kSecondNominalForce, 0.0, 0.0));
    advancer->SynchronizeAfterAcceptedContextChange();
    constexpr double kSecondTarget = 0.35;
    const double second_dt = kSecondTarget - kFirstTarget;
    const double second_acceleration = -kSecondNominalForce / kSliderMass;
    const double expected_q2 =
        restarted_state[0] + restarted_state[1] * second_dt +
        0.5 * second_acceleration * second_dt * second_dt;
    const double expected_v2 =
        restarted_state[1] + second_acceleration * second_dt;
    const double expected_z2 =
        kRestartedSeriesForce *
        std::exp(-(kSeriesStiffness / kSeriesDamping) * second_dt);
    advancer->AdvanceTo(kSecondTarget);
    system.CopyContinuousState(*accepted, observed);
    const bool second_segment_matches =
        Near(observed[0], expected_q2) && Near(observed[1], expected_v2) &&
        std::abs(observed[series_range.start()] - expected_z2) <=
            1.0e-5 * std::max(1.0, std::abs(expected_z2));
    if (!second_segment_matches) {
        std::printf("force-plan second segment measured [% .17g, % .17g, "
                    "% .17g], expected [% .17g, % .17g, % .17g]\n",
                    observed[0], observed[1], observed[series_range.start()],
                    expected_q2, expected_v2, expected_z2);
    }
    Expect(second_segment_matches,
           "explicit accepted-context synchronization updates nominal force "
           "and restarts from the externally replaced Maxwell state");
}

void CheckRealRhsFailureRequiresSynchronization(
    TestIntegrationMethod recipe) {
    MultibodyModel model;
    const auto massless = model.AddRigidBody("massless", MakeInertia(0.0, 0.0));
    model.AddRevoluteJoint("singular", model.world_frame(),
                           model.body_frame(massless),
                           Eigen::Vector3d::UnitZ(), 0.0);
    model.SetGravityVector(Eigen::Vector3d::Zero());
    model.Finalize();
    const SystemAssemblyDescription description(model);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto accepted = system.CreateDefaultRuntimeContext(0.0);
    Eigen::VectorXd before(2);
    system.CopyContinuousState(*accepted, before);

    auto advancer =
        MakeSystemAdvancer(recipe, system, plan, *accepted,
                           MakeTolerances(2));
    ExpectExceptionContaining(
        [&] { advancer->AdvanceTo(0.1); }, "positive-definite",
        "a singular articulated inertia fails after the real RHS is entered");
    Eigen::VectorXd after(2);
    system.CopyContinuousState(*accepted, after);
    Expect(accepted->time_seconds() == 0.0 && after == before,
           "an RHS failure cannot publish trial time or state");

    ExpectLogicErrorContaining(
        [&] { advancer->AdvanceTo(0.1); }, "synchronize",
        "a failed system advance blocks reuse before explicit synchronization");
    ExpectLogicErrorContaining(
        [&] { advancer->AdvanceTo(0.0); }, "synchronize",
        "a failed system advance also blocks a same-time request before "
        "explicit synchronization");
    advancer->SynchronizeAfterAcceptedContextChange();
    ExpectExceptionContaining(
        [&] { advancer->AdvanceTo(0.1); }, "positive-definite",
        "synchronization reopens the backend even when the model remains "
        "singular");
    system.CopyContinuousState(*accepted, after);
    Expect(accepted->time_seconds() == 0.0 && after == before,
           "a repeated physical failure still leaves the accepted endpoint");
}

void CheckForeignAcceptedContextIsRejected() {
    DampedRotorFixture first_fixture;
    DampedRotorFixture second_fixture;
    const SystemAssemblyDescription first_description(first_fixture.model);
    const SystemAssemblyDescription second_description(second_fixture.model);
    const SystemInstance first(first_description);
    const SystemInstance second(second_description);
    const CompiledSystemPlan first_plan(first);
    auto foreign_context = second.CreateDefaultRuntimeContext(0.0);

    ExpectInvalidArgument(
        [&] {
            (void)SystemContinuousStateAdvancer(
                first, first_plan, *foreign_context, SystemIntegrationConfiguration{orvd::integrators::CvodeBdf2Configuration{MakeTolerances(2)}},
                NoCallTimeAppliedForces{});
        },
        "a system advancer refuses an accepted context from another system");
}

}  // namespace

int main() {
    CheckHeldTorqueTicks();
    CheckAtomicAcceptedTimeAndState();
    CheckSystemIntegrationRecipeIdentity();
    for (auto method : {TestIntegrationMethod::kCvodeBdf2, TestIntegrationMethod::kCvodeBdf5,
                        TestIntegrationMethod::kRadau5}) {
        CheckUnchangedPublicTarget(method);
        CheckTwoCommandGrids(method);
    }
    CheckHeldAngleInGravityTorque();
    for (const auto recipe :
         {TestIntegrationMethod::kCvodeBdf2,
          TestIntegrationMethod::kRadau5}) {
        CheckHeldAngleAcrossAcceptedBoundary(recipe);
        CheckCommitAndDampingSynchronization(recipe);
        CheckDenseStateSamplingTransaction(recipe);
        CheckRealForcePlanAndNominalForceSynchronization(recipe);
        CheckRealRhsFailureRequiresSynchronization(recipe);
    }
    CheckForeignAcceptedContextIsRejected();
    if (failure_count != 0) {
        std::printf("%d system continuous-state assertion(s) failed\n",
                    failure_count);
        return 1;
    }
    std::printf("system continuous-state advancement contract verified\n");
    return 0;
}
