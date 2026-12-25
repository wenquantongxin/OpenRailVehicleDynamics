// Constrained advances of the geared pendulum, four-bar linkages and rectangular Bricard.

#include <algorithm>
#include <array>
#include <cmath>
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
#include "radau5_continuous_state_advancer.h"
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
    std::unique_ptr<MultibodyConstraints> constraints;
    std::unique_ptr<SystemInstance> system;
    std::unique_ptr<CompiledSystemPlan> plan;
    std::unique_ptr<SystemRuntimeContext> context;

    explicit FourBar(const Dimensions& stated) : dimensions(stated) {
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
        const SystemAssemblyDescription description(model, {}, constraints.get());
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

// Without gravity a parallelogram turns at a constant rate. At its dead points all rods lie in one
// line, and the coupler could begin to turn against the crank.
void CheckDeadPoint() {
    constexpr Dimensions parallelogram{0.3, 0.8, 0.3, 0.8, 0.0};
    constexpr double start_angle = pi - 1.0, rate = 1.0;  // One second ahead of it.

    // The advance ends next to the dead point, for loose tolerances and after a restart as for
    // others, and hands over what it reached.
    const std::array<SystemIntegrationMethodConfiguration, 3> methods{
        CvodeBdf5Configuration{Tolerances(1e-3)}, CvodeBdf5Configuration{Tolerances(1e-7)},
        Radau5Configuration{Tolerances(1e-7)}};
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
            "'end_pin along", "no way past the dead point");
        Expect(samples.cols() == 3, "samples up to where it stopped");
        for (Eigen::Index i = 0; i < samples.cols(); ++i)
            ExpectNear(linkage.Angle(samples.col(i)),
                       start_angle + times[static_cast<std::size_t>(i)], 1e-6, "a sample");
        const double left = 1.0 - linkage.context->time_seconds();
        Expect(left > 2e-4 && left < 5e-3, "close to the dead point, but not at it");
        ExpectNear(linkage.AngleNow(), pi - left, 1e-6, "the end of the last step is kept");
    }

    // Other reasons to stop near it are reported as they are.
    FourBar busy(parallelogram);
    busy.Start(start_angle, rate);
    SystemContinuousStateAdvancer limited(
        *busy.system, *busy.plan, *busy.context,
        SystemIntegrationConfiguration{CvodeBdf5Configuration{Tolerances(1e-7)}, 30},
        NoCallTimeAppliedForces{});
    ExpectThrows<ContinuousStateNumericalFailure>([&] { limited.AdvanceTo(2.0); }, "exceeded 30",
                                                  "a limit on the work");

    // With a rocker longer by ten micrometres there is no dead point: just before, the rocker turns
    // back sharply. Steps far longer than that must not end where the parallelogram would be.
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
    motion.AdvanceTo(0.2);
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
    FourBar linkage(kCrankAndRocker);
    linkage.Start(0.4, 1.0);
    ExpectThrows<std::invalid_argument>(
        [&] { (void)linkage.MakeAdvancer(ZhaiConfiguration{0.001}); }, "radau5",
        "a method that does not close constraints");
    FourBar flat({0.3, 0.8, 0.3, 0.8, 9.81});
    ExpectThrows<std::invalid_argument>(
        [&] { (void)flat.MakeAdvancer(CvodeBdf5Configuration{Tolerances(1e-7)}); },
        "'end_pin along", "a start at a dead point");
}

}  // namespace

int main() {
    CheckGearedPendulum();
    CheckOneTurn();
    CheckLoads();
    CheckDeadPoint();
    CheckRectangularBricard();
    CheckRefusals();
    if (failure_count == 0) std::printf("PASS advance with constraints\n");
    return failure_count == 0 ? 0 : 1;
}
