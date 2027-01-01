// Constrained advances of the geared pendulum, four-bar linkages and rectangular Bricard.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "../multibody_constraints/rectangular_bricard.h"
#include "cvode_continuous_state_advancer.h"
#include "newmark_continuous_state_advancer.h"
#include "radau5_continuous_state_advancer.h"
#include "system_coordinate_problem.h"
#include "system_integration_test_configuration.h"
#include "zhai_continuous_state_advancer.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

namespace {

using namespace orvd::integrators;
using namespace orvd::multibody_constraints;
using namespace orvd::system_assembly;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::VectorXd;
using orvd::integrators::internal::NewmarkContinuousStateAdvancer;
using orvd::integrators::internal::ZhaiContinuousStateAdvancer;
using orvd::multibody_model::JointHandle;
using orvd::multibody_model::MultibodyModel;
using orvd::multibody_model::RigidBodyHandle;
using orvd::multibody_model::WorldFrameOwner;
using orvd::multibody_runtime::FixedFramePoseParameters;
using std::numbers::pi;

int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (condition) return;
    std::printf("FAIL %s\n", description.c_str());
    ++failure_count;
}

void ExpectNear(double actual, double expected, double tolerance, const std::string& description) {
    const bool is_near = std::abs(actual - expected) <= tolerance;
    if (!is_near) std::printf("  %.12g instead of %.12g\n", actual, expected);
    Expect(is_near, description);
}

template <typename Failure>
void ExpectThrows(const auto& call, const char* part, const char* description) {
    std::string message = "nothing was thrown";
    try {
        call();
    } catch (const Failure& failure) {
        message = failure.what();
        if (message.contains(part)) return;
    }
    std::printf("  %s\n", message.c_str());
    Expect(false, description);
}

Vector2d Along(double angle) { return {std::cos(angle), std::sin(angle)}; }

// Uniform rods of 1 kg/m: a crank about the origin, a rocker about a pin on the x axis and, above
// both, the coupler between their ends. Everything follows from the angle of the crank.
struct Dimensions {
    double crank, coupler, rocker, ground, gravity;

    [[nodiscard]] std::array<double, 2> CalcOtherAngles(double angle) const {
        const Vector2d elbow = crank * Along(angle);
        const Vector2d to_pin = Vector2d(ground, 0.0) - elbow;
        const double reach = to_pin.norm();
        const double coupler_angle =
            std::atan2(to_pin.y(), to_pin.x()) +
            std::acos((reach * reach + coupler * coupler - rocker * rocker) /
                      (2.0 * reach * coupler));
        const Vector2d on_rocker = elbow + coupler * Along(coupler_angle) - Vector2d(ground, 0.0);
        return {coupler_angle, std::atan2(on_rocker.y(), on_rocker.x())};
    }
    // The ends of the coupler.
    [[nodiscard]] std::array<Vector2d, 2> CalcEnds(double angle) const {
        const Vector2d elbow = crank * Along(angle);
        return {elbow, elbow + coupler * Along(CalcOtherAngles(angle)[0])};
    }
    // The sum of the masses times their positions.
    [[nodiscard]] Vector2d CalcFirstMoment(double angle) const {
        const auto [elbow, end] = CalcEnds(angle);
        return 0.5 * (crank * elbow + coupler * (elbow + end) +
                      rocker * (Vector2d(ground, 0.0) + end));
    }
    // By which the squared rate of the crank gives twice the kinetic energy.
    [[nodiscard]] double CalcInertia(double angle) const {
        const auto [coupler_angle, rocker_angle] = CalcOtherAngles(angle);
        const auto across = [](double of) { return Vector2d(-std::sin(of), std::cos(of)); };
        const Vector2d elbow = crank * across(angle);
        const Vector2d end = crank * std::sin(coupler_angle - angle) /
                             std::sin(coupler_angle - rocker_angle) * across(rocker_angle);
        return (crank * elbow.squaredNorm() + rocker * end.squaredNorm() +
                coupler * (elbow.squaredNorm() + elbow.dot(end) + end.squaredNorm())) /
               3.0;
    }
    [[nodiscard]] double CalcRate(double angle, double start_angle, double start_rate) const {
        const double drop =
            gravity * (CalcFirstMoment(start_angle).y() - CalcFirstMoment(angle).y());
        return std::sqrt((CalcInertia(start_angle) * start_rate * start_rate + 2.0 * drop) /
                         CalcInertia(angle));
    }
};

struct FourBar {
    Dimensions dimensions;
    MultibodyModel model;
    std::array<JointHandle, 3> joints;  // Of the crank, the coupler and the rocker.
    std::unique_ptr<orvd::forces::VehicleForcePlan> spring;
    std::unique_ptr<MultibodyConstraints> constraints;
    std::unique_ptr<SystemInstance> system;
    std::unique_ptr<CompiledSystemPlan> plan;
    std::unique_ptr<SystemRuntimeContext> context;

    explicit FourBar(const Dimensions& stated, bool diagonal_spring = false) : dimensions(stated) {
        const std::array lengths{stated.crank, stated.coupler, stated.rocker};
        std::array<RigidBodyHandle, 3> rods;
        for (std::size_t i = 0; i < 3; ++i) {
            const double moment = lengths[i] * lengths[i] / 3.0;
            rods[i] = model.AddRigidBody(std::array{"crank_rod", "coupler_rod", "rocker_rod"}[i],
                                         {lengths[i],
                                          {0.5 * lengths[i], 0.0, 0.0},
                                          {1e-3 * moment, moment, moment},
                                          Vector3d::Zero()});
        }
        const auto at = [](double x) {
            return FixedFramePoseParameters{Eigen::Matrix3d::Identity(), {x, 0.0, 0.0}};
        };
        const auto pin = model.AddFixedFrame("pin", WorldFrameOwner{}, at(stated.ground));
        const auto elbow = model.AddFixedFrame("elbow", rods[0], at(stated.crank));
        const Vector3d z = Vector3d::UnitZ();
        joints = {
            model.AddRevoluteJoint("crank", model.world_frame(), model.body_frame(rods[0]), z, 0.0),
            model.AddRevoluteJoint("coupler", elbow, model.body_frame(rods[1]), z, 0.0),
            model.AddRevoluteJoint("rocker", pin, model.body_frame(rods[2]), z, 0.0)};
        const auto coupler_end = model.AddFixedFrame("coupler_end", rods[1], at(stated.coupler));
        const auto rocker_end = model.AddFixedFrame("rocker_end", rods[2], at(stated.rocker));
        model.SetGravityVector({0.0, -stated.gravity, 0.0});
        model.Finalize();
        constraints = std::make_unique<MultibodyConstraints>(
            model, std::vector<Constraint>{FramePairConstraint{
                       "end_pin", coupler_end, rocker_end, {true, true, false},
                       HeldRotation::kNothing}});
        if (diagonal_spring) {
            orvd::forces::VehicleForceElementCollection elements;
            elements.point_to_point_linear_spring_dampers.push_back(
                {"spring", {model.world_frame()}, {rocker_end}, 1.0, 300.0, 12.0});
            spring = std::make_unique<orvd::forces::VehicleForcePlan>(model, std::move(elements));
        }
        const SystemAssemblyDescription description(model, {.vehicle = spring.get()},
                                                     constraints.get());
        system = std::make_unique<SystemInstance>(description);
        plan = std::make_unique<CompiledSystemPlan>(*system);
        context = system->CreateDefaultRuntimeContext(0.0);
    }

    [[nodiscard]] MultibodyComponentView Mechanism() const {
        return system->GetMultibodyComponentView(*context, system->multibody_component());
    }
    // The rate is that of the crank; the others follow.
    void Start(double angle, double rate) {
        const auto [coupler_angle, rocker_angle] = dimensions.CalcOtherAngles(angle);
        VectorXd positions(3), velocities = VectorXd::Zero(3);
        const std::array stated{angle, coupler_angle - angle, rocker_angle};
        for (std::size_t i = 0; i < 3; ++i)
            positions[model.GetJointPositionRange(joints[i]).start()] = stated[i];
        velocities[model.GetJointVelocityRange(joints[0]).start()] = rate;
        const auto mechanism = Mechanism();
        model.SetGeneralizedState(&mechanism.context(), positions, velocities);
        constraints->AssemblePositions({}, mechanism.context(), *mechanism.constraint_workspace());
        const std::array<CoordinateOwner, 2> followers{joints[1], joints[2]};
        constraints->AssembleVelocities(followers, mechanism.context(),
                                        *mechanism.constraint_workspace());
    }
    [[nodiscard]] double Angle(const auto& state, std::size_t joint = 0) const {
        return state[model.GetJointPositionRange(joints[joint]).start()];
    }
    [[nodiscard]] double AngleNow() const { return Angle(context->generalized_positions()); }
    [[nodiscard]] double RateNow() const {
        return context->generalized_velocities()[model.GetJointVelocityRange(joints[0]).start()];
    }
    // By how much positions or velocities miss the constraint.
    [[nodiscard]] double CalcLargestError() const {
        const auto mechanism = Mechanism();
        const auto& workspace = *mechanism.constraint_workspace();
        constraints->CalcEquations(mechanism.context(), *mechanism.constraint_workspace());
        const VectorXd rates = workspace.velocity_jacobian() * context->generalized_velocities();
        return std::max(workspace.position_errors().lpNorm<Eigen::Infinity>(),
                        rates.lpNorm<Eigen::Infinity>());
    }
    [[nodiscard]] SystemContinuousStateAdvancer MakeAdvancer(
        SystemIntegrationMethodConfiguration method) const {
        return SystemContinuousStateAdvancer(*system, *plan, *context,
                                             SystemIntegrationConfiguration{std::move(method)},
                                             NoCallTimeAppliedForces{});
    }
};

ContinuousStateErrorTolerances Tolerances(double relative) {
    return {relative, VectorXd::Constant(6, 1e-2 * relative)};
}

constexpr Dimensions kCrankAndRocker{0.3, 0.9, 0.7, 0.8, 9.81};

// Inspect the numerical endpoints before any closing of interpolated samples.
void CheckClosedSteps(const SystemInstance& system, SystemRuntimeContext& context,
                      ContinuousStateAdvancer& steps, double stop, const std::string& name) {
    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
    auto& workspace = *component.constraint_workspace();
    VectorXd state(system.continuous_state_size()), dense(state.size());
    steps.CopyCurrentState(state);
    double largest_gap = 0.0, largest_rate = 0.0;
    while (true) {
        const VectorXd start = state;
        const auto step = steps.AdvanceOneInternalStepToward(stop, state);
        steps.CopyDenseState(step.start_time_seconds, dense);
        Expect((dense - start).isZero(1e-13), name + ": dense start");
        steps.CopyDenseState(step.end_time_seconds, dense);
        Expect((dense - state).isZero(1e-13), name + ": dense end");
        system.SetTimeAndContinuousState(context, step.end_time_seconds, state);
        system.constraints()->CalcEquations(component.context(), workspace);
        const VectorXd rates = workspace.velocity_jacobian() * context.generalized_velocities();
        if (!workspace.position_errors().allFinite() || !rates.allFinite()) {
            Expect(false, name + ": non-finite endpoint");
            return;
        }
        largest_gap = std::max(largest_gap, workspace.position_errors().norm());
        largest_rate = std::max(largest_rate, rates.norm());
        if (step.reached_stop) break;
    }
    ExpectNear(largest_gap, 0.0, 3e-13, name + ": closed positions at every step");
    ExpectNear(largest_rate, 0.0, 1e-12, name + ": admissible velocities at every step");
}

void CheckRadauSteps(const SystemInstance& system, const CompiledSystemPlan& plan,
                     const SystemRuntimeContext& start, double stop, const std::string& name) {
    auto trial = system.CreateDefaultRuntimeContext(start.time_seconds());
    SystemRhsBridge rhs(system, plan, *trial, NoCallTimeAppliedForces{});
    rhs.SynchronizeContextLocalDataFrom(start);
    VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(start, state);
    const ContinuousStateErrorTolerances tolerances(1e-8, VectorXd::Constant(state.size(), 1e-10));
    Radau5ContinuousStateAdvancer steps(rhs, start.time_seconds(), state, tolerances);
    CheckClosedSteps(system, *trial, steps, stop, name);
}

// The time it takes the crank to go round once is an integral over a smooth period, which equal
// weights find to rounding.
void CheckOneTurn() {
    constexpr double angle = 0.4, rate = 12.0;
    constexpr int point_count = 1000;
    double turn = 0.0;
    for (int i = 0; i < point_count; ++i)
        turn += 2.0 * pi / point_count /
                kCrankAndRocker.CalcRate(2.0 * pi * i / point_count, angle, rate);
    const auto run = [&](SystemIntegrationMethodConfiguration method, double tolerance,
                         const std::string& name) {
        FourBar linkage(kCrankAndRocker);
        linkage.Start(angle, rate);
        const double start = linkage.AngleNow();
        linkage.MakeAdvancer(std::move(method)).AdvanceTo(turn);
        ExpectNear(linkage.AngleNow(), start + 2.0 * pi, tolerance, name + ": back at its angle");
        ExpectNear(linkage.RateNow(), rate, 20.0 * tolerance, name + ": back at its rate");
        ExpectNear(linkage.CalcLargestError(), 0.0, 1e-12, name + ": closed");
    };
    run(CvodeBdf2Configuration{Tolerances(1e-7)}, 2e-4, "BDF2");
    run(CvodeBdf5Configuration{Tolerances(1e-9)}, 1e-6, "BDF5");
    run(Radau5Configuration{Tolerances(1e-9)}, 1e-6, "Radau5");
    FourBar linkage(kCrankAndRocker);
    linkage.Start(angle, rate);
    CheckRadauSteps(*linkage.system, *linkage.plan, *linkage.context, turn, "Radau5 four-bar");
}

// A pendulum drives a wheel at n times its angular speed. A separate vertical slide held
// against gravity checks that reactions include coupling forces as well as torques.
void CheckGearedPendulum() {
    constexpr double n = -3.0, amplitude = 1.25, gravity = 9.81;
    constexpr double wheel_inertia = 0.05, inertia = 2.0 * 0.25 + n * n * wheel_inertia;
    constexpr double restoring = 2.0 * gravity * 0.4;
    MultibodyModel model;
    const auto pendulum = model.AddRigidBody(
        "pendulum", {2.0, {0.0, 0.0, 0.4}, {0.25, 0.25, 0.09}, Vector3d::Zero()});
    const auto wheel = model.AddRigidBody(
        "wheel", {1.0, Vector3d::Zero(), Vector3d::Constant(wheel_inertia), Vector3d::Zero()});
    const auto slider = model.AddRigidBody(
        "slider", {1.0, Vector3d::Zero(), Vector3d::Ones(), Vector3d::Zero()});
    const auto pivot = model.AddRevoluteJoint(
        "pivot", model.world_frame(), model.body_frame(pendulum), Vector3d::UnitY(), 0.0);
    const auto axle = model.AddRevoluteJoint(
        "axle", model.world_frame(), model.body_frame(wheel), Vector3d::UnitY(), 0.0);
    const auto slide = model.AddPrismaticJoint(
        "slide", model.world_frame(), model.body_frame(slider), Vector3d::UnitZ(), 0.0);
    model.SetGravityVector({0.0, 0.0, gravity});
    model.Finalize();
    const MultibodyConstraints constraints(
        model, {CoordinateCouplingConstraint{"gears", {{pivot, -n}, {axle, 1.0}}, 0.0},
                CoordinateCouplingConstraint{"support", {{slide, 1.0}}, 0.0}});
    const SystemAssemblyDescription description(model, {}, &constraints);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto context = system.CreateDefaultRuntimeContext(0.0);
    const auto component = system.GetMultibodyComponentView(*context, system.multibody_component());
    auto& workspace = *component.constraint_workspace();
    const int angle = model.GetJointPositionRange(pivot).start();
    const int spin = model.GetJointVelocityRange(pivot).start();
    const int rotation = model.GetJointPositionRange(axle).start();
    const int speed = model.GetJointVelocityRange(axle).start();
    VectorXd q = VectorXd::Zero(3), v = VectorXd::Zero(3);
    q[angle] = amplitude;
    v[speed] = 1.0;
    model.SetGeneralizedState(&component.context(), q, v);
    const std::array<CoordinateOwner, 1> follows{axle};
    constraints.AssemblePositions(follows, component.context(), workspace);
    constraints.AssembleVelocities(follows, component.context(), workspace);

    VectorXd derivatives(6);
    plan.CalcStateTimeDerivatives(*context, derivatives);
    const double acceleration = -restoring * std::sin(amplitude) / inertia;
    const double torque = wheel_inertia * n * acceleration;
    ExpectNear(derivatives.tail(3)[spin], acceleration, 1e-13, "reflected wheel inertia");
    ExpectNear(derivatives.tail(3)[speed], n * acceleration, 1e-13, "wheel acceleration");
    const auto balance = plan.CalcGeneralizedForceBalance(*context, derivatives.tail(3));
    ExpectNear(balance.Residual().norm(), 0.0, 1e-13, "coupling loads in the force balance");
    const auto reactions = plan.CalcJointReactions(*context);
    if (reactions.size() != 3) {
        Expect(false, "expected reactions at both shafts and the slide");
        return;
    }
    ExpectNear(reactions.at(0).torque_in_world_newton_metres.y(), -n * torque, 1e-13,
               "pivot torque");
    ExpectNear(reactions.at(1).torque_in_world_newton_metres.y(), torque, 1e-13, "axle torque");
    ExpectNear(reactions.at(2).force_in_world_newtons.z(), -gravity, 1e-13, "slide support");
    const auto loads = constraints.CalcCouplingLoads(workspace.multipliers());
    using orvd::multibody_model::AppliedRevoluteJointTorque;
    const auto* gear = loads.size() >= 2
        ? std::get_if<AppliedRevoluteJointTorque>(&loads[1].load) : nullptr;
    Expect(gear && gear->joint == axle &&
               std::abs(gear->torque_newton_metres - torque) <= 1e-13,
           "gear torque from the wheel's own inertia");

    // Integrate dt from the energy equation with sin(theta/2) = sin(amplitude/2) sin(phi).
    const double k = std::sin(0.5 * amplitude);
    const double bottom_speed = 2.0 * k * std::sqrt(restoring / inertia);
    double quarter = 0.0;
    constexpr double width = 0.5 * pi / 128;
    for (int i = 0; i < 128; ++i) {
        const double sine = k * std::sin((i + 0.5) * width);
        quarter += width * std::sqrt(inertia / (restoring * (1.0 - sine * sine)));
    }
    CheckRadauSteps(system, plan, *context, 4 * quarter, "Radau5 geared pendulum");
    const SystemIntegrationConfiguration integration{CvodeBdf5Configuration{Tolerances(1e-11)}};
    SystemContinuousStateAdvancer advancer(system, plan, *context, integration,
                                           NoCallTimeAppliedForces{});
    for (int step = 1; step <= 4; ++step) {
        advancer.AdvanceTo(step * quarter);
        const double expected_angle = amplitude * std::cos(step * 0.5 * pi);
        const double expected_rate = -bottom_speed * std::sin(step * 0.5 * pi);
        ExpectNear(context->generalized_positions()[angle], expected_angle, 1e-8, "swing angle");
        ExpectNear(context->generalized_velocities()[spin], expected_rate, 1e-8, "swing speed");
        ExpectNear(context->generalized_positions()[rotation], n * expected_angle, 1e-8,
                   "unwrapped wheel angle");
        ExpectNear(context->generalized_velocities()[speed], n * expected_rate, 1e-8,
                   "wheel speed");
    }
}

// What the pins in the world carry together moves the centre of mass. The accelerations that the
// constraint allows need no other generalized force.
void CheckLoads() {
    constexpr double angle = 2.2, rate = -7.0, gravity = kCrankAndRocker.gravity;
    FourBar linkage(kCrankAndRocker);
    VectorXd derivatives(6);
    const auto calc_accelerations = [&](double at_angle, double at_rate) -> VectorXd {
        linkage.Start(at_angle, at_rate);
        linkage.plan->CalcStateTimeDerivatives(*linkage.context, derivatives);
        return derivatives.tail(3);
    };
    const VectorXd accelerations = calc_accelerations(angle, rate);
    // Loads do not depend on what was asked for before.
    const auto start_with_other_loads = [&] {
        calc_accelerations(1.0, 1.0);
        linkage.Start(angle, rate);
    };

    // I a'' + I' a'^2 / 2 + V' = 0.
    constexpr double step = 1e-4;
    const double inertia_slope = (kCrankAndRocker.CalcInertia(angle + step) -
                                  kCrankAndRocker.CalcInertia(angle - step)) /
                                 (2.0 * step);
    const Vector2d before = kCrankAndRocker.CalcFirstMoment(angle - step);
    const Vector2d here = kCrankAndRocker.CalcFirstMoment(angle);
    const Vector2d after = kCrankAndRocker.CalcFirstMoment(angle + step);
    const Vector2d slope = (after - before) / (2.0 * step);
    const double acceleration =
        -(0.5 * inertia_slope * rate * rate + gravity * slope.y()) /
        kCrankAndRocker.CalcInertia(angle);
    ExpectNear(accelerations[linkage.model.GetJointVelocityRange(linkage.joints[0]).start()],
               acceleration, 1e-5, "acceleration of the crank");

    const Vector2d momentum_change =
        slope * acceleration + (after - 2.0 * here + before) / (step * step) * rate * rate;
    start_with_other_loads();
    Vector3d carried = Vector3d::Zero();
    for (const auto& reaction : linkage.plan->CalcJointReactions(*linkage.context))
        if (reaction.joint != linkage.joints[1]) carried += reaction.force_in_world_newtons;
    const double weight =
        gravity * (kCrankAndRocker.crank + kCrankAndRocker.coupler + kCrankAndRocker.rocker);
    ExpectNear((carried - Vector3d(momentum_change.x(), momentum_change.y() + weight, 0.0)).norm(),
               0.0, 1e-4, "load on the pins in the world");

    start_with_other_loads();
    const auto balance =
        linkage.plan->CalcGeneralizedForceBalance(*linkage.context, accelerations);
    ExpectNear(balance.Residual().lpNorm<Eigen::Infinity>(), 0.0, 1e-11, "balanced forces");
}

// Without gravity a parallelogram turns at a constant rate. Its singular positions
// occur when all four bars line up and the pin equations lose independence.
void CheckSingularPosition() {
    constexpr Dimensions parallelogram{0.3, 0.8, 0.3, 0.8, 0.0};
    constexpr double start_angle = pi - 1.0, rate = 1.0;  // One second ahead of it.

    // Even with loose tolerances or after a restart, the advance stops near the
    // singular position and returns what it reached.
    const std::array<SystemIntegrationMethodConfiguration, 5> methods{
        CvodeBdf5Configuration{Tolerances(1e-3)}, CvodeBdf5Configuration{Tolerances(1e-7)},
        Radau5Configuration{Tolerances(1e-7)}, ZhaiConfiguration{0.001},
        test::NewmarkSettings(0.05, 0)};
    for (const auto& method : methods) {
        FourBar linkage(parallelogram);
        linkage.Start(start_angle, rate);
        auto advancer = linkage.MakeAdvancer(method);
        advancer.AdvanceTo(0.95);
        advancer.SynchronizeAfterAcceptedContextChange();
        const std::array times{0.95, 0.96, 0.98, 2.0};
        Eigen::MatrixXd samples;
        ExpectThrows<AdvanceStoppedByConstraints>(
            [&] {
                try {
                    (void)advancer.AdvanceToWithDenseStateSamples(times.back(), times);
                } catch (const AdvanceStoppedByConstraints& stop) {
                    samples = stop.state_samples;
                    throw;
                }
            },
            "'end_pin along", "advance stopped near the singular position");
        // The first nominal Newmark step from 0.95 ends at the singular position.
        // The later samples require at least one reduced step to have succeeded.
        Expect(samples.cols() == 3, "samples up to where it stopped");
        for (Eigen::Index i = 0; i < samples.cols(); ++i)
            ExpectNear(linkage.Angle(samples.col(i)),
                       start_angle + times[static_cast<std::size_t>(i)], 1e-6, "a sample");
        const double left = 1.0 - linkage.context->time_seconds();
        Expect(left > 2e-4 && left < 5e-3, "close to the singular position, but not at it");
        ExpectNear(linkage.AngleNow(), pi - left, 1e-6, "the end of the last step is kept");
    }

    // A step from far away cannot cross the singular position. Zhai will not subdivide it.
    FourBar crossing(parallelogram);
    crossing.Start(start_angle, rate);
    auto coarse = crossing.MakeAdvancer(ZhaiConfiguration{0.25});
    coarse.AdvanceTo(0.75);
    VectorXd last(6), after(6);
    crossing.system->CopyContinuousState(*crossing.context, last);
    ExpectThrows<ConstraintFailure>([&] { coarse.AdvanceTo(1.0); }, "singular position",
                                    "a large step fails with its own cause");
    crossing.system->CopyContinuousState(*crossing.context, after);
    Expect(last == after && crossing.context->time_seconds() == 0.75,
           "a failed Zhai step keeps the accepted endpoint");
    ExpectThrows<std::logic_error>([&] { coarse.AdvanceTo(0.8); }, "synchronize",
                                   "a failed Zhai step requires synchronization");
    coarse.SynchronizeAfterAcceptedContextChange();
    coarse.AdvanceTo(0.8);
    ExpectNear(crossing.AngleNow(), start_angle + 0.8, 1e-12, "restart with a shorter step");

    // Other reasons to stop near it are reported as they are.
    FourBar busy(parallelogram);
    busy.Start(start_angle, rate);
    SystemContinuousStateAdvancer limited(
        *busy.system, *busy.plan, *busy.context,
        SystemIntegrationConfiguration{CvodeBdf5Configuration{Tolerances(1e-7)}, 30},
        NoCallTimeAppliedForces{});
    const auto settings = limited.effective_settings();
    const auto& projection = std::get<EffectiveBdfSettings>(settings.method).projection;
    Expect(projection && !projection->project_error_estimate && projection->minimum_step_seconds == 1e-12,
           "constrained BDF reports projection and its minimum step");
    ExpectThrows<ContinuousStateNumericalFailure>([&] { limited.AdvanceTo(2.0); }, "exceeded 30",
                                                  "a limit on the work");

    // With a rocker ten micrometres longer, the rocker turns back sharply without
    // reaching a singular position. A long step must still follow the turn.
    constexpr Dimensions nearly_parallel{0.3, 0.8, 0.30001, 0.8, 0.0};
    FourBar turning(nearly_parallel);
    turning.Start(start_angle, rate);
    turning.MakeAdvancer(CvodeBdf2Configuration{Tolerances(1e-4)}).AdvanceTo(2.0);
    const double angle = turning.AngleNow();
    const double rocker_angle = turning.Angle(turning.context->generalized_positions(), 2);
    ExpectNear(std::remainder(rocker_angle - nearly_parallel.CalcOtherAngles(angle)[1], 2.0 * pi),
               0.0, 1e-9, "the rocker has turned back");
    ExpectNear(turning.RateNow(), nearly_parallel.CalcRate(angle, start_angle, rate), 1e-2,
               "at the rate that its energy gives");
}

void CheckSpringFourBar(test::TestIntegrationMethod method) {
    const bool newmark = method == test::TestIntegrationMethod::kNewmark;
    const std::string name = newmark ? "Newmark spring linkage" : "Zhai spring linkage";
    constexpr double initial_angle = 5.0 * pi / 6.0, stop = 0.05;
    const auto state = [](const FourBar& linkage) {
        VectorXd result(6);
        linkage.system->CopyContinuousState(*linkage.context, result);
        return result;
    };
    const auto pin_force = [](const FourBar& linkage) {
        (void)linkage.plan->CalcJointReactions(*linkage.context);
        const auto mechanism = linkage.Mechanism();
        const auto forces = linkage.constraints->CalcReactions(
            mechanism.context(), mechanism.constraint_workspace()->multipliers());
        return forces.at(0).force_in_world_newtons;
    };
    FourBar reference(kCrankAndRocker, true);
    reference.Start(initial_angle, 0.0);
    reference.MakeAdvancer(CvodeBdf5Configuration{Tolerances(1e-12)}).AdvanceTo(stop);
    const auto expected = state(reference);
    const auto expected_force = pin_force(reference);
    // Bound the coarsest run, then require at least a factor of three per halving.
    double position_limit = 1e-4, velocity_limit = 1e-2, force_limit = 0.02;
    double restart_position_limit = 2e-4, restart_velocity_limit = 1e-2;
    for (const int count : {25, 50, 100}) {
        const double step = stop / count;
        FourBar linkage(kCrankAndRocker, true);
        linkage.Start(initial_angle, 0.0);
        SystemIntegrationMethodConfiguration integration = ZhaiConfiguration{step};
        if (newmark) {
            integration = test::NewmarkSettings(step, 0);
            linkage.context->SetCoreCount(4);
        }
        auto motion = linkage.MakeAdvancer(integration);
        const int split = count * 2 / 5;
        VectorXd checkpoint;
        for (int i = 1; i <= count; ++i) {
            motion.AdvanceTo(i * step);
            ExpectNear(linkage.CalcLargestError(), 0.0, 1e-12, name + " endpoint");
            if (i == split) checkpoint = state(linkage);
        }
        Expect(motion.integration_statistics().successful_internal_step_count ==
                   static_cast<std::uint64_t>(count),
               name + " takes one step per interval");
        const auto continuous = state(linkage);
        Expect(continuous.tail(3).norm() > 0.01, name + " moves from rest");
        const double position = (continuous - expected).head(3).norm();
        const double velocity = (continuous - expected).tail(3).norm();
        const double force = (pin_force(linkage) - expected_force).norm();
        ExpectNear(position, 0.0, position_limit, name + " angles against BDF5");
        ExpectNear(velocity, 0.0, velocity_limit, name + " rates against BDF5");
        ExpectNear(force, 0.0, force_limit, name + " pin force against BDF5");
        position_limit = position / 3.0;
        velocity_limit = velocity / 3.0;
        force_limit = force / 3.0;
        if (newmark) {
            FourBar serial(kCrankAndRocker, true);
            serial.Start(initial_angle, 0.0);
            serial.context->SetCoreCount(1);
            auto one = serial.MakeAdvancer(integration);
            for (int i = 1; i <= count; ++i) one.AdvanceTo(i * step);
            Expect(std::memcmp(continuous.data(), state(serial).data(),
                               static_cast<std::size_t>(continuous.size()) * sizeof(double)) == 0,
                   "parallel Newmark changed the constrained four-bar state");
            continue;
        }

        // Stopping on the grid preserves the history. Explicit synchronization clears it
        // and must give the same result as starting a fresh integration at the checkpoint.
        const auto restore = [&] {
            linkage.system->SetTimeAndContinuousState(*linkage.context, split * step, checkpoint);
        };
        restore();
        motion.SynchronizeAfterAcceptedContextChange();
        motion.AdvanceTo(stop);
        const auto restarted = state(linkage);
        restore();
        linkage.MakeAdvancer(ZhaiConfiguration{step}).AdvanceTo(stop);
        Expect(state(linkage) == restarted, "Zhai restarts with a fresh history");
        const double turn = (restarted - continuous).head(3).norm();
        const double rate = (restarted - continuous).tail(3).norm();
        ExpectNear(turn, 0.0, restart_position_limit, "Zhai restart changes angles by O(h²)");
        ExpectNear(rate, 0.0, restart_velocity_limit, "Zhai restart changes rates by O(h²)");
        restart_position_limit = turn / 3.0;
        restart_velocity_limit = rate / 3.0;
    }
}

template <typename Advancer>
VectorXd CheckCoordinateSteps(const SystemInstance& system, const CompiledSystemPlan& plan,
                              const SystemRuntimeContext& start, double stop,
                              const auto& configuration, const std::string& name) {
    auto trial = system.CreateDefaultRuntimeContext(start.time_seconds());
    using orvd::integrators::internal::SystemCoordinateProblem;
    SystemCoordinateProblem problem(system, plan, *trial, NoCallTimeAppliedForces{});
    problem.SynchronizeContextLocalDataFrom(start);
    VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(start, state);
    Advancer steps(problem, start.time_seconds(), state, configuration);
    CheckClosedSteps(system, *trial, steps, stop, name);
    Expect(steps.diagnostics().endpoint_projection_change_count > 0,
           name + ": the problem reports corrections so endpoint derivatives can be refreshed");
    steps.CopyCurrentState(state);
    return state;
}

void CheckTurningBody() {
    // The point one metre behind the centre is pinned to the world. In the absence of
    // gravity the whole motion is a uniform rotation, with seven coordinates and six speeds.
    MultibodyModel model;
    const auto body = model.AddRigidBody(
        "rod", {1.0, Vector3d::Zero(), Vector3d::Constant(0.5), Vector3d::Zero()});
    model.DeclareFreeBody(body);
    const auto end = model.AddFixedFrame("end", body, {Eigen::Matrix3d::Identity(), {-1, 0, 0}});
    model.SetGravityVector(Vector3d::Zero());
    model.Finalize();
    const MultibodyConstraints constraints(
        model, {FramePairConstraint{"pin", model.world_frame(), end, {true, true, true}}});
    const SystemAssemblyDescription description(model, {}, &constraints);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    auto start = system.CreateDefaultRuntimeContext(0.0);
    VectorXd state(13);
    state << -2, 0, 0, 0, 1, 0, 0, 0, 0, 3, 0, 3, 0;
    system.SetTimeAndContinuousState(*start, 0.0, state);
    plan.RequireIndependentConstraints(*start);
    const auto final_state = CheckCoordinateSteps<ZhaiContinuousStateAdvancer>(
        system, plan, *start, 0.05, ZhaiConfiguration{0.001}, "Zhai pinned body");
    ExpectNear(final_state.head(4).norm(), 2.0, 1e-14, "Zhai keeps the quaternion length");
    ExpectNear(final_state[3], -2.0 * std::sin(0.075), 1e-6, "Zhai retains the rotation");
    ExpectNear(final_state[9], 3.0, 1e-4, "Zhai angular velocity in physical coordinates");
}

void CheckRectangularBricard() {
    orvd::multibody_constraints::tests::RectangularBricard loop(2);
    const MultibodyConstraints constraints(loop.model, {loop.closure});
    const SystemAssemblyDescription description(loop.model, {}, &constraints);
    const SystemInstance system(description);
    const CompiledSystemPlan plan(system);
    const auto accepted = system.CreateDefaultRuntimeContext(0.0);
    const auto component =
        system.GetMultibodyComponentView(*accepted, system.multibody_component());
    constexpr double relative = 1e-8;
    const ContinuousStateErrorTolerances tolerances(relative, VectorXd::Constant(10, 1e-10));
    const SystemIntegrationConfiguration integration{CvodeBdf5Configuration{tolerances}};
    SystemContinuousStateAdvancer motion(system, plan, *accepted, integration,
                                          NoCallTimeAppliedForces{});
    const auto zhai = CheckCoordinateSteps<ZhaiContinuousStateAdvancer>(
        system, plan, *accepted, 0.05, ZhaiConfiguration{0.001}, "Zhai Bricard");
    const auto newmark = CheckCoordinateSteps<NewmarkContinuousStateAdvancer>(
        system, plan, *accepted, 0.05, test::NewmarkSettings(0.001, 0), "Newmark Bricard");
    const std::array times{0.0, 0.05, 0.2};
    const auto samples = motion.AdvanceToWithDenseStateSamples(times.back(), times);
    ExpectNear((zhai - samples.col(1)).head(5).norm(), 0.0, 1e-5, "Zhai Bricard angles");
    ExpectNear((zhai - samples.col(1)).tail(5).norm(), 0.0, 1e-5, "Zhai Bricard rates");
    ExpectNear((newmark - samples.col(1)).head(5).norm(), 0.0, 1e-5, "Newmark Bricard angles");
    ExpectNear((newmark - samples.col(1)).tail(5).norm(), 0.0, 1e-5, "Newmark Bricard rates");
    motion.SynchronizeAfterAcceptedContextChange();
    motion.AdvanceTo(0.4);

    // A replay context inherits the start, even when created well into the motion.
    auto replay = system.CreateDefaultRuntimeContext(0.0);
    system.CopyContextLocalData(*accepted, *replay);
    VectorXd state(10), derivative(10), replayed(10);
    system.CopyContinuousState(*accepted, state);
    system.SetTimeAndContinuousState(*replay, accepted->time_seconds(), state);
    plan.CalcStateTimeDerivatives(*accepted, derivative);
    plan.CalcStateTimeDerivatives(*replay, replayed);
    const auto other = system.GetMultibodyComponentView(*replay, system.multibody_component());
    const auto& workspace = *component.constraint_workspace();
    ExpectNear((derivative - replayed).norm(), 0.0, 1e-12, "Bricard: accelerations on replay");
    ExpectNear((workspace.multipliers() - other.constraint_workspace()->multipliers()).norm(),
               0.0, 1e-12, "Bricard: the same load distribution on replay");

    CheckRadauSteps(system, plan, *accepted, 2.0, "Radau5 Bricard");
    SystemRhsBridge rhs(system, plan, *replay, NoCallTimeAppliedForces{});
    CvodeContinuousStateAdvancer steps(rhs, accepted->time_seconds(), state, tolerances,
                                      orvd::integrators::internal::MaximumBdfOrder::kFifth);
    CheckClosedSteps(system, *accepted, steps, 2.0, "BDF5 Bricard");
    Expect(accepted->generalized_positions().norm() > 0.1,
           "Bricard moves despite its fifth equation");
}

void CheckRefusals() {
    FourBar flat({0.3, 0.8, 0.3, 0.8, 9.81});
    ExpectThrows<std::invalid_argument>(
        [&] { (void)flat.MakeAdvancer(CvodeBdf5Configuration{Tolerances(1e-7)}); },
        "'end_pin along", "a start at a singular position");
}

}  // namespace

int main() {
    CheckGearedPendulum();
    CheckOneTurn();
    CheckLoads();
    CheckSpringFourBar(test::TestIntegrationMethod::kZhai);
    CheckSpringFourBar(test::TestIntegrationMethod::kNewmark);
    CheckTurningBody();
    CheckSingularPosition();
    CheckRectangularBricard();
    CheckRefusals();
    if (failure_count == 0) std::printf("PASS advance with constraints\n");
    return failure_count == 0 ? 0 : 1;
}
