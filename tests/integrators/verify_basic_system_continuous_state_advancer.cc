#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <omp.h>

#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_assembly_description.h"

#include "system_integration_test_configuration.h"
#include "newmark_continuous_state_advancer.h"
#include "system_coordinate_problem.h"
#include "system_derivative_batch.h"

void VerifyBasicSystemHeldInputSynchronization();

namespace {

using orvd::integrators::ContinuousStateErrorTolerances;
using orvd::integrators::ContinuousStateNumericalFailure;
using orvd::integrators::NoCallTimeAppliedForces;
using orvd::integrators::SystemContinuousStateAdvancer;
using orvd::integrators::NewmarkConfiguration;
using orvd::integrators::SystemIntegrationConfiguration;
using orvd::integrators::test::TestIntegrationMethod;
using orvd::integrators::ZhaiConfiguration;
using orvd::multibody_model::JointHandle;
using orvd::multibody_model::MultibodyModel;
using orvd::multibody_model::RigidBodyHandle;
using orvd::multibody_runtime::RigidBodyInertiaParameters;
using orvd::system_assembly::CompiledSystemPlan;
using orvd::system_assembly::SystemAssemblyDescription;
using orvd::system_assembly::SystemInstance;
using orvd::system_assembly::SystemRuntimeContext;

using Recipe = TestIntegrationMethod;
using Configuration = SystemIntegrationConfiguration;
using Failure = ContinuousStateNumericalFailure;

// The factory borrows both the immutable system and its compiled plan.
template <class SystemArgument, class PlanArgument>
concept CanMakeConfiguredAdvancer = requires(
    Configuration configuration, SystemRuntimeContext& accepted) {
    SystemContinuousStateAdvancer(
        std::declval<SystemArgument>(), std::declval<PlanArgument>(), accepted,
        std::move(configuration), NoCallTimeAppliedForces{});
};
static_assert(CanMakeConfiguredAdvancer<const SystemInstance&, const CompiledSystemPlan&>);
static_assert(CanMakeConfiguredAdvancer<SystemInstance&, CompiledSystemPlan&>);
static_assert(!CanMakeConfiguredAdvancer<SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanMakeConfiguredAdvancer<const SystemInstance&&, const CompiledSystemPlan&>);
static_assert(!CanMakeConfiguredAdvancer<const SystemInstance&, CompiledSystemPlan&&>);
static_assert(!CanMakeConfiguredAdvancer<const SystemInstance&, const CompiledSystemPlan&&>);

void Expect(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

void Near(double actual, double expected, double tolerance, const std::string& message) {
    Expect(std::isfinite(actual) && std::abs(actual - expected) <= tolerance,
           message + ": actual=" + std::to_string(actual) +
               ", expected=" + std::to_string(expected));
}

template <typename Exception = std::invalid_argument, typename Operation>
void Throws(Operation&& operation, const std::string& message) {
    bool caught = false;
    try {
        operation();
    } catch (const Exception&) {
        caught = true;
    }
    Expect(caught, message);
}

RigidBodyInertiaParameters Inertia(double mass = 1.0,
                                  Eigen::Vector3d moments = Eigen::Vector3d::Constant(0.3)) {
    RigidBodyInertiaParameters result;
    result.mass_kilograms = mass;
    result.center_of_mass_in_body_frame.setZero();
    result.unit_inertia_moments = moments;
    result.unit_inertia_products.setZero();
    return result;
}

Eigen::Vector4d QuaternionEntries(const Eigen::Matrix3d& rotation) {
    const Eigen::Quaterniond quaternion(rotation);
    return {quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z()};
}

Eigen::Matrix3d QuaternionRotation(const Eigen::Vector4d& q) {
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized().toRotationMatrix();
}

Eigen::Matrix3d RpyRotation(const Eigen::Vector3d& q) {
    return (Eigen::AngleAxisd(q[2], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(q[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(q[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
}

double AngleError(const Eigen::Matrix3d& actual, const Eigen::Matrix3d& expected) {
    return Eigen::AngleAxisd(expected.transpose() * actual).angle();
}

// These fixtures assemble the real multibody/force/system chain. Their exact
// solutions are used only for initial data and final error measurement.
struct SystemFixture {
    MultibodyModel model;
    std::unique_ptr<orvd::forces::VehicleForcePlan> forces;
    std::unique_ptr<SystemInstance> system;
    std::unique_ptr<CompiledSystemPlan> plan;

    void Finish(orvd::forces::VehicleForceElementCollection elements = {}, double gravity = 0) {
        model.SetGravityVector({0, 0, gravity});
        model.Finalize();
        forces = std::make_unique<orvd::forces::VehicleForcePlan>(model, std::move(elements));
        const SystemAssemblyDescription description(model, {.vehicle = forces.get()});
        system = std::make_unique<SystemInstance>(description);
        plan = std::make_unique<CompiledSystemPlan>(*system);
    }

    Eigen::VectorXd DefaultPhysicalState() const {
        const auto context = system->CreateDefaultRuntimeContext(0.0);
        Eigen::VectorXd result(system->continuous_state_size());
        system->CopyContinuousState(*context, result);
        return result;
    }
};

struct FreeTopFixture final : SystemFixture {
    RigidBodyHandle body;
    const Eigen::Matrix3d initial_rotation = RpyRotation({0.2, -0.25, 0.3});
    const Eigen::Vector3d translation_velocity{0.2, -0.1, 0.3};
    const Eigen::Vector3d initial_position{0.4, -0.2, 0.6};
    const Eigen::Vector3d initial_body_omega{0.7, 0.0, 0.9};

    FreeTopFixture() {
        body = model.AddRigidBody("free_top", Inertia(2.0, {0.3, 0.3, 0.5}));
        model.DeclareFreeBody(body);
        Finish();
    }

    Eigen::Matrix3d ExactRotation(double t) const {
        const Eigen::Vector3d momentum_per_mass =
            initial_rotation * Eigen::Vector3d(0.3 * 0.7, 0.0, 0.5 * 0.9);
        const double body_precession_rate = (0.5 - 0.3) / 0.3 * 0.9;
        return Eigen::AngleAxisd(momentum_per_mass.norm() / 0.3 * t,
                                  momentum_per_mass.normalized()).toRotationMatrix() *
               initial_rotation *
               Eigen::AngleAxisd(-body_precession_rate * t,
                                  Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }

    Eigen::VectorXd ExactPhysicalState(double t) const {
        auto result = DefaultPhysicalState();
        const auto qr = model.GetFreeBodyPositionRange(body);
        const auto vr = model.GetFreeBodyVelocityRange(body);
        const int velocity_start = system->generalized_velocities_state_range().start();
        const Eigen::Matrix3d rotation = ExactRotation(t);
        result.segment<4>(qr.start()) = 1.7 * QuaternionEntries(rotation);
        result.segment<3>(qr.start() + 4) = initial_position + t * translation_velocity;
        const double rate = (0.5 - 0.3) / 0.3 * 0.9;
        const Eigen::Vector3d body_omega(0.7 * std::cos(rate * t),
                                       0.7 * std::sin(rate * t), 0.9);
        result.segment<3>(velocity_start + vr.start()) = rotation * body_omega;
        result.segment<3>(velocity_start + vr.start() + 3) = translation_velocity;
        return result;
    }
};

struct BallRpyFixture final : SystemFixture {
    JointHandle joint;
    const Eigen::Vector3d initial_rpy{0.2, -0.3, 0.4};
    const Eigen::Vector3d world_omega{0.55, -0.35, 0.4};

    BallRpyFixture() {
        const auto body = model.AddRigidBody("ball_body", Inertia());
        joint = model.AddBallRpyJoint("ball", model.world_frame(), model.body_frame(body),
                                      initial_rpy);
        Finish();
    }

    Eigen::Matrix3d ExactRotation(double t) const {
        return Eigen::AngleAxisd(t * world_omega.norm(), world_omega.normalized())
                   .toRotationMatrix() * RpyRotation(initial_rpy);
    }

    Eigen::VectorXd ExactPhysicalState(double t) const {
        auto result = DefaultPhysicalState();
        const auto qr = model.GetJointPositionRange(joint);
        const auto vr = model.GetJointVelocityRange(joint);
        result.segment<3>(qr.start()) = ExactRotation(t).eulerAngles(2, 1, 0).reverse();
        result.segment<3>(system->generalized_velocities_state_range().start() + vr.start()) =
            world_omega;
        return result;
    }
};

orvd::forces::VehicleForceElementCollection SliderElements(
    const MultibodyModel& model, RigidBodyHandle anchor, RigidBodyHandle slider) {
    using namespace orvd::forces;
    VehicleForceElementCollection elements;
    elements.series_spring_viscous_dampers.push_back(SeriesSpringViscousDamper{
        "moving_maxwell", {model.body_frame(anchor)}, {model.body_frame(slider)},
        ForceElementAxis::kLongitudinal, 4.0, 2.0});
    elements.translational_spring_dampers.push_back(TranslationalSpringDamper{
        "nominal_slot", {model.body_frame(anchor)}, {model.body_frame(slider)},
        Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    return elements;
}

struct SliderMaxwellFixture final : SystemFixture {
    RigidBodyHandle anchor;
    RigidBodyHandle slider;
    JointHandle joint;

    SliderMaxwellFixture() {
        anchor = model.AddRigidBody("anchor", Inertia());
        slider = model.AddRigidBody("slider", Inertia());
        model.AddWeldJoint("anchor_weld", model.world_frame(), model.body_frame(anchor));
        joint = model.AddPrismaticJoint("slide", model.body_frame(anchor),
                                        model.body_frame(slider), Eigen::Vector3d::UnitX(), 0.0);
        Finish(SliderElements(model, anchor, slider));
    }

    Eigen::VectorXd ExactPhysicalState(double t) const {
        // q'=v, v'=-F, F'=4v-2F, with (q,v,F)(0)=(0.2,0.7,0.4).
        const double omega = std::sqrt(3.0);
        const double a = 0.7;
        const double b = (0.7 - 0.4) / omega;
        const double c = std::cos(omega * t);
        const double s = std::sin(omega * t);
        const double decay = std::exp(-t);
        const double integral_cos = (decay * (-c + omega * s) + 1.0) / 4.0;
        const double integral_sin = (decay * (-s - omega * c) + omega) / 4.0;
        Eigen::VectorXd result(3);
        result << 0.2 + a * integral_cos + b * integral_sin,
                  decay * (a * c + b * s),
                  decay * ((a - omega * b) * c + (b + omega * a) * s);
        return result;
    }
};

Configuration Settings(Recipe recipe, const SystemFixture& fixture, double h,
                       std::size_t budget = 1000000) {
    if (recipe == Recipe::kZhai) return Configuration{ZhaiConfiguration{h}, budget};
    Expect(recipe == Recipe::kNewmark, "test requires a basic mechanical recipe");
    const int nz = fixture.system->internal_state_range().size();
    return Configuration{orvd::integrators::test::NewmarkSettings(h, nz), budget};
}

std::unique_ptr<SystemContinuousStateAdvancer> Make(
    const SystemFixture& fixture, SystemRuntimeContext& accepted,
    Configuration configuration) {
    return std::make_unique<SystemContinuousStateAdvancer>(
        *fixture.system, *fixture.plan, accepted, std::move(configuration),
        NoCallTimeAppliedForces{});
}

Eigen::VectorXd Physical(const SystemFixture& fixture,
                         const SystemRuntimeContext& accepted) {
    Eigen::VectorXd result(fixture.system->continuous_state_size());
    fixture.system->CopyContinuousState(accepted, result);
    return result;
}

void Unchanged(const SystemFixture& fixture, const SystemRuntimeContext& accepted,
               double time, const Eigen::VectorXd& state, const std::string& message) {
    Expect(accepted.time_seconds() == time && Physical(fixture, accepted) == state,
           message);
}

void CheckColumnCountLimitsWorkers() {
    SliderMaxwellFixture fixture;
    const auto advance = [&](int cores) {
        auto context = fixture.system->CreateDefaultRuntimeContext(0.0);
        fixture.system->SetContinuousState(*context, fixture.ExactPhysicalState(0.0));
        context->SetCoreCount(cores);
        auto advancer = Make(fixture, *context, Configuration{
            orvd::integrators::CvodeBdf2Configuration{{1e-11, Eigen::Vector3d::Constant(1e-13)}}});
        advancer->AdvanceTo(0.125);
        return std::pair{Physical(fixture, *context), advancer->integration_statistics()};
    };
    const auto [state, work] = advance(4);
    const int expected = std::min(fixture.system->continuous_state_size(), omp_get_num_procs());
    Expect(work.requested_dense_finite_difference_jacobian_worker_count == expected &&
               work.peak_jacobian_worker_count == expected &&
               work.peak_contact_worker_count == 0,
           "the three independent columns should use all available cores up to three");

    Expect(state == advance(1).first,
           "the three independent columns must give the serial result");
}

void CheckNewmarkWorkers(const auto& fixture) {
    const int columns = fixture.model.num_generalized_positions() +
                        fixture.system->internal_state_range().size();
    const auto run = [&](int cores) {
        auto context = fixture.system->CreateDefaultRuntimeContext(0.0);
        fixture.system->SetContinuousState(*context, fixture.ExactPhysicalState(0.0));
        context->SetCoreCount(cores);
        auto advancer = Make(fixture, *context, Settings(Recipe::kNewmark, fixture, 0.125));
        advancer->AdvanceTo(0.25);
        const auto work = advancer->integration_statistics();
        const int expected = std::min({columns, cores, omp_get_num_procs()});
        Expect(work.requested_dense_finite_difference_jacobian_worker_count == expected &&
                   work.peak_jacobian_worker_count == expected &&
                   work.linear_solver_right_hand_side_evaluation_count ==
                       work.jacobian_evaluation_count * static_cast<std::uint64_t>(columns),
               "Newmark must use one column per coordinate and internal state");
        return Physical(fixture, *context);
    };
    const auto serial = run(1);
    const auto parallel = run(columns + 1);
    Expect(std::memcmp(serial.data(), parallel.data(),
                       static_cast<std::size_t>(serial.size()) * sizeof(double)) == 0,
           "parallel Newmark changed the physical state");
}

void CheckResetStatistics(const SystemContinuousStateAdvancer& advancer) {
    const auto statistics = advancer.integration_statistics();
    Expect(statistics.successful_internal_step_count == 0 &&
               statistics.right_hand_side_evaluation_count == 1 &&
               statistics.linear_solver_right_hand_side_evaluation_count == 0 &&
               statistics.nonlinear_solver_iteration_count == 0 &&
               statistics.nonlinear_solver_convergence_failure_count == 0 &&
               statistics.jacobian_evaluation_count == 0 &&
               statistics.linear_solver_setup_count == 0,
           "successful synchronization resets work/history and counts its initial RHS");
}

void CheckIdentityAndStepHistory(Recipe recipe) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    if (recipe == Recipe::kNewmark) accepted->SetCoreCount(1);
    const auto initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.125));
    Expect(advancer->method_identifier() == orvd::integrators::test::MethodIdentifier(recipe),
           "factory retains the requested basic method identity");
    CheckResetStatistics(*advancer);
    Unchanged(fixture, *accepted, 0.0, initial, "factory construction preserves accepted state");

    advancer->AdvanceTo(0.125);
    advancer->AdvanceTo(0.25);
    const auto after_two = advancer->integration_statistics();
    Expect(after_two.successful_internal_step_count == 2,
           "two public calls preserve actual successful-step/projection counts");
    if (recipe == Recipe::kZhai) {
        Expect(after_two.right_hand_side_evaluation_count == 3 &&
                   after_two.linear_solver_right_hand_side_evaluation_count == 0 &&
                   after_two.jacobian_evaluation_count == 0 &&
                   after_two.linear_solver_setup_count == 0 &&
                   after_two.nonlinear_solver_iteration_count == 0 &&
                   after_two.requested_dense_finite_difference_jacobian_worker_count == 0,
               "Zhai owns no Newton resources and evaluates one accepted endpoint RHS per step");
    } else {
        Expect(after_two.jacobian_evaluation_count > 0 &&
                   after_two.jacobian_evaluation_count == after_two.linear_solver_setup_count &&
                   after_two.jacobian_evaluation_count == after_two.nonlinear_solver_iteration_count &&
                   after_two.linear_solver_right_hand_side_evaluation_count ==
                       2 * after_two.jacobian_evaluation_count &&
                   after_two.requested_dense_finite_difference_jacobian_worker_count == 1,
               "Newmark exposes serial full two-unknown Jacobian costs separately from ordinary RHS");
    }

    advancer->AdvanceTo(0.3125);  // A genuine H/2 stop.
    advancer->AdvanceTo(0.4375);  // Return to H starts once more.
    advancer->AdvanceTo(0.5625);  // This second H is a normal recurrence.
    Expect(advancer->integration_statistics().successful_internal_step_count == 5,
           "actual stop lengths, not public calls, determine Zhai restart history");
}

using orvd::forces::TimeCurve;
using orvd::forces::TimeInterpolation;

struct DrivenMass : SystemFixture {
    explicit DrivenMass(std::vector<orvd::forces::TimeValue> loads, double mass = 1,
                        double gravity = 0) {
        const auto body = model.AddRigidBody("mass", Inertia(mass));
        model.DeclareFreeBody(body);
        orvd::forces::VehicleForceElementCollection elements;
        for (auto& load : loads)
            elements.prescribed_forces.push_back(
                {"push_" + std::to_string(elements.prescribed_forces.size()),
                 {model.world_frame()}, {model.body_frame(body)}, {{1, 0, 0}, std::move(load)}});
        Finish(std::move(elements), gravity);
    }
};

// Unit inertia, damping 2. For a linear ramp use the exact solution. With three
// knots only the middle curvature is nonzero. Integrate the resulting quadratic
// angular rate on each segment separately, without sampling the force plan.
std::vector<Eigen::Vector2d> RotorResponse(const std::vector<orvd::forces::TimePoint>& points) {
    const auto width = [&](int i) { return points[i + 1].time_seconds - points[i].time_seconds; };
    const auto slope = [&](int i) { return (points[i + 1].value - points[i].value) / width(i); };
    if (points.size() == 2) {
        const auto exact = [&](double t) {
            const double speed = -slope(0) * std::expm1(-2 * t);
            return Eigen::Vector2d(slope(0) * t - speed / 2, speed);
        };
        // The slope uses the supplied times, but switching follows the stop clock.
        const auto tick = [](double t) { return std::round(t * 1e9) * 1e-9; };
        const double ramp = tick(points.back().time_seconds) - tick(points.front().time_seconds);
        return {exact(ramp / 2), exact(ramp)};
    }

    const double curvature = 3 * (slope(1) - slope(0)) / (width(0) + width(1));
    Eigen::Vector2d state = Eigen::Vector2d::Zero();
    std::vector<Eigen::Vector2d> result;
    for (int i : {0, 1}) {
        const auto rhs = [&](double u, const Eigen::Vector2d& y) {
            const double x = i == 0 ? u : 1 - u;
            const double change = width(i) * curvature * (3 * x * x - 1) / 6;
            const double rate = slope(i) + (i == 0 ? change : -change);
            return Eigen::Vector2d(y[1], 2 * (rate - y[1]));
        };
        constexpr int steps = 200;
        const double dt = width(i) / steps;
        for (int j = 0; j < steps; ++j) {
            const double mid = (j + .5) / steps;
            const auto a = rhs(double(j) / steps, state);
            const auto b = rhs(mid, state + dt / 2 * a);
            const auto c = rhs(mid, state + dt / 2 * b);
            const auto d = rhs(double(j + 1) / steps, state + dt * c);
            state += dt / 6 * (a + 2 * b + 2 * c + d);
            if (j + 1 == steps / 2 || j + 1 == steps) result.push_back(state);
        }
    }
    return result;
}

void CheckDrivenRotor(std::vector<orvd::forces::TimePoint> points) {
    SystemFixture f;
    const auto rotor = f.model.AddRigidBody("rotor", Inertia(1, Eigen::Vector3d::Ones()));
    const auto parent = f.model.world_frame(), child = f.model.body_frame(rotor);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    const auto joint = f.model.AddRevoluteJoint("hinge", parent, child, axis, 0.0);
    orvd::forces::VehicleForceElementCollection elements;
    const TimeCurve angle{TimeInterpolation::kNaturalCubic, points};
    elements.revolute_spring_dampers.push_back(
        {"damper", {parent}, {child}, joint, axis, {0.0, 2.0, angle, 0.0}});
    f.Finish(std::move(elements));

    if (points.size() == 2) {
        for (const auto recipe : {Recipe::kNewmark, Recipe::kZhai}) {
            auto state = f.system->CreateDefaultRuntimeContext(0);
            const double stop = std::round(points.front().time_seconds * 1e9) * 1e-9;
            auto advance = Make(f, *state, Settings(recipe, f, stop - .2e-9));
            advance->AdvanceTo(stop);
            Expect(Physical(f, *state).isZero(0),
                   "a step in the same nanosecond must not activate the ramp early");
        }
    }
    auto reference = RotorResponse(points);
    const double duration = points.back().time_seconds - points.front().time_seconds;
    std::vector<double> times;
    for (std::size_t i = 1; i < points.size(); ++i) {
        const double end = points[i].time_seconds;
        times.push_back(std::round((points[i - 1].time_seconds + end) * 5e8) * 1e-9);
        times.push_back(std::round(end * 1e9) * 1e-9);
    }
    const auto last = reference.back();
    const double speed = last[1] * std::exp(-2 * .001);
    reference.emplace_back(last[0] + (last[1] - speed) / 2, speed);
    times.push_back(times.back() + .001);

    for (auto method : {Recipe::kCvodeBdf2, Recipe::kCvodeBdf5, Recipe::kRadau5,
                        Recipe::kNewmark, Recipe::kZhai}) {
        const bool fixed = method == Recipe::kNewmark || method == Recipe::kZhai;
        Eigen::Vector2d coarse_error;
        for (bool fine : {false, true}) {
            const double r = fine ? 1e-8 : 1e-6;
            const double h = (times[1] - times[0]) / (fine ? 400 : 200);
            const double start = fixed ? times[1] - 3 * (times[1] - times[0]) : 0.0;
            auto accepted = f.system->CreateDefaultRuntimeContext(start);
            accepted->SetCoreCount(fine ? 4 : 1);
            auto settings = fixed ? Settings(method, f, h)
                                  : Configuration{orvd::integrators::test::OdeMethod(
                                        method, ContinuousStateErrorTolerances(
                                            r, Eigen::VectorXd::Constant(2, r / 100)))};
            auto advance = Make(f, *accepted, std::move(settings));
            std::vector<double> endpoints;
            std::vector<double> samples{start};
            samples.insert(samples.end(), times.begin(), times.end());
            const auto y = advance->AdvanceToWithDenseStateSamples(
                times.back(), samples, [&](double t) { endpoints.push_back(t); });
            const double error = fine ? 1e-5 : 1e-4;
            Eigen::Vector2d peak = Eigen::Vector2d::Zero();
            for (std::size_t i = 0; i < times.size(); ++i) {
                Expect(std::ranges::count(endpoints, times[i]) == 1,
                       "reach every commanded midpoint and segment end once");
                Near(y(0, i + 1), reference[i][0], error * duration, "driven rotor angle");
                Near(y(1, i + 1), reference[i][1], error, "driven rotor speed");
                peak = peak.cwiseMax((y.col(i + 1) - reference[i]).cwiseAbs());
            }
            if (fixed && fine) {
                for (int k : {0, 1}) {
                    const double order = std::log2(coarse_error[k] / peak[k]);
                    Expect(order >= 1.8 && order <= 2.2,
                           "second order across rate jumps: " + std::to_string(order));
                }
            }
            if (!fine) coarse_error = peak;
            if (points.back().value == 0)
                Expect(y(1, 1) > 0 && y(1, 4) < 0, "the rotor reverses on the return ramp");
        }
    }
}

// One of two identical dampers commands 2 rad/s on each side. The net torque
// vanishes at 1 rad/s even though both tables have nonzero endpoint slopes.
void CheckAlternatingCommands(Recipe method) {
    SystemFixture f;
    const auto rotor = f.model.AddRigidBody("rotor", Inertia(1, Eigen::Vector3d::Ones()));
    const auto parent = f.model.world_frame(), child = f.model.body_frame(rotor);
    const Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    const auto joint = f.model.AddRevoluteJoint("hinge", parent, child, axis, 0.0);
    orvd::forces::VehicleForceElementCollection elements;
    constexpr double stop = .125;
    for (double begin : {stop - 1, stop}) {
        const TimeCurve angle{TimeInterpolation::kNaturalCubic, {{begin, 0}, {begin + 1, 2}}};
        elements.revolute_spring_dampers.push_back(
            {begin < 0 ? "first" : "second", {parent}, {child}, joint, axis, {0., 2., angle, 0.}});
    }
    f.Finish(std::move(elements));
    auto settings = method == Recipe::kNewmark || method == Recipe::kZhai
        ? Settings(method, f, stop / 4)
        : Configuration{orvd::integrators::test::OdeMethod(
              method, ContinuousStateErrorTolerances(1e-8, Eigen::Vector2d::Constant(1e-10)))};
    const Eigen::Vector2d initial(0, 1);
    auto state = f.system->CreateDefaultRuntimeContext(0);
    const auto reset = [&] {
        f.system->SetTimeAndContinuousState(*state, 0, initial);
        return Make(f, *state, settings);
    };
    auto advance = reset();
    constexpr double end = 2 * stop;
    const auto y = advance->AdvanceToWithDenseStateSamples(
        end, std::array{0., stop, end}, [&](double) {
            Unchanged(f, *state, 0, initial, "no partial commit at an internal restart");
        });
    for (int i : {1, 2}) {
        Near(y(0, i), i * stop, 1e-12, "alternating commands preserve uniform rotation");
        Near(y(1, i), 1, 1e-12, "alternating commands preserve angular velocity");
    }
    const auto check_point = [&](SystemRuntimeContext& context) {
        auto body = f.system->GetMultibodyComponentView(context, f.system->multibody_component());
        std::array<orvd::forces::RevoluteSpringDamperObservation, 2> loads;
        f.forces->CalcRevoluteSpringDamperObservations(stop, body.context(), loads);
        for (const auto& load : loads)
            Near(load.torque_newton_metres, 2, 1e-12, "both point values use the table slope");
    };
    auto replay = f.system->CreateDefaultRuntimeContext(stop);
    f.system->SetContinuousState(*replay, y.col(1));
    check_point(*replay);

    const auto total = advance->integration_statistics();
    for (bool synchronize : {false, true}) {
        advance = reset();
        advance->AdvanceTo(stop);
        check_point(*state);
        advance->AdvanceTo(stop);
        const auto left = advance->integration_statistics();
        if (synchronize) advance->SynchronizeAfterAcceptedContextChange();
        advance->AdvanceTo(end);
        const auto right = advance->integration_statistics();
        const auto accounted = [&](auto member) {
            return total.*member == right.*member + (synchronize ? left.*member : 0);
        };
        using Work = orvd::integrators::ContinuousStateIntegrationStatistics;
        Expect(Physical(f, *state) == y.col(2) &&
                   accounted(&Work::successful_internal_step_count) &&
                   accounted(&Work::right_hand_side_evaluation_count) &&
                   accounted(&Work::linear_solver_right_hand_side_evaluation_count) &&
                   accounted(&Work::error_test_failure_count) &&
                   accounted(&Work::nonlinear_solver_iteration_count) &&
                   accounted(&Work::nonlinear_solver_convergence_failure_count) &&
                   accounted(&Work::linear_solver_setup_count) &&
                   accounted(&Work::jacobian_evaluation_count),
               "a coincident control update and a rate jump need just one restart");
    }
    settings.maximum_internal_steps_per_advance = total.successful_internal_step_count - 1;
    advance = reset();
    Throws<Failure>([&] { advance->AdvanceTo(end); }, "one budget across rate jumps");
    Unchanged(f, *state, 0, initial, "budget failure leaves the previous public state");
    advance->SynchronizeAfterAcceptedContextChange();
    advance->AdvanceTo(stop);
    Unchanged(f, *state, stop, y.col(1), "retry uses the original side of the jump");
}

// A sample on the millisecond grid can fall just a few ulps past a step
// boundary. Free fall gives an independent check of every sample.
void CheckDenseSamplesAcrossBdfStops(Recipe recipe) {
    DrivenMass f({TimeCurve{TimeInterpolation::kSmoothStep5,
                            {{-.5, 1}, {0, 2}, {.9, 5}, {1, 5}, {2, 0}}}}, 52, 9.81);
    auto sampled = f.system->CreateDefaultRuntimeContext(0);
    auto plain = f.system->CreateDefaultRuntimeContext(0);
    Eigen::VectorXd absolute = Eigen::VectorXd::Constant(13, 1e-6);
    absolute.head(7).setConstant(1e-7);
    const Configuration settings{orvd::integrators::test::OdeMethod(
        recipe, ContinuousStateErrorTolerances(1e-6, absolute))};
    auto dense = Make(f, *sampled, settings);
    auto direct = Make(f, *plain, settings);
    const auto work = [](const SystemContinuousStateAdvancer& advancer) {
        const auto s = advancer.integration_statistics();
        return std::array{s.successful_internal_step_count, s.right_hand_side_evaluation_count,
                          s.linear_solver_right_hand_side_evaluation_count, s.error_test_failure_count,
                          s.nonlinear_solver_iteration_count, s.nonlinear_solver_convergence_failure_count,
                          s.linear_solver_setup_count, s.jacobian_evaluation_count};
    };
    for (int start = 0; start < 1000; start += 250) {
        std::array<double, 251> times;
        for (int i = 0; i <= 250; ++i) times[i] = (start + i) / 1000.0;
        const auto samples = dense->AdvanceToWithDenseStateSamples(times.back(), times);
        direct->AdvanceTo(times.back());
        Expect(samples.cols() == 251, "one sample per requested time including both ends");
        for (int i = 0; i <= 250; ++i)
            Near(samples(12, i), 9.81 * times[i], 1e-6, "vertical velocity at each millisecond");
        Unchanged(f, *sampled, times.back(), Physical(f, *plain), "sampling changed the endpoint");
        Expect(work(*dense) == work(*direct), "sampling changed BDF work");
    }
}

void CheckPulse(Recipe recipe, double h) {
    DrivenMass f({TimeCurve{TimeInterpolation::kSmoothStep5,
                            {{3, 0}, {3.1, 30}, {3.3, 30}, {3.4, 0}}}});
    auto accepted = f.system->CreateDefaultRuntimeContext(0);
    auto settings = h > 0 ? Settings(recipe, f, h)
                          : Configuration{orvd::integrators::test::OdeMethod(
                                recipe, ContinuousStateErrorTolerances(
                                    1e-8, Eigen::VectorXd::Constant(13, 1e-10)))};
    auto advancer = Make(f, *accepted, std::move(settings));
    std::vector<double> endpoints;
    const auto samples = advancer->AdvanceToWithDenseStateSamples(
        4, std::array{0., 3., 3.025, 4.}, [&](double t) {
            Expect(accepted->time_seconds() == 0, "internal stops must not commit early");
            endpoints.push_back(t);
        });
    for (int ms : {3000, 3050, 3100, 3300, 3350, 3400})
        Expect(std::ranges::count(endpoints, static_cast<double>(ms) * 1000000 * 1e-9) == 1,
               "reach each knot and changing segment midpoint exactly once");
    Expect(samples.cols() == 4 && samples(10, 1) == 0 && accepted->time_seconds() == 4,
           "the mass stays at rest until the pulse and internal stops add no samples");
    Near(samples(10, 3), 9.0, 1e-5, "30 N for 0.2 s plus two half ramps on a kilogram");
}

void CheckStopClock(Recipe recipe) {
    constexpr double target = 3 * 0.01;
    const auto endpoints = [&](const DrivenMass& f, double step, double end) {
        auto state = f.system->CreateDefaultRuntimeContext(0);
        auto advance = Make(f, *state, Settings(recipe, f, step));
        std::vector<double> steps;
        const auto samples = advance->AdvanceToWithDenseStateSamples(
            end, std::array{0., end / 3, end}, [&](double t) { steps.push_back(t); });
        Expect(steps.back() == end && samples.cols() == 3, "retain exact time and output count");
        return steps;
    };
    Expect(endpoints(DrivenMass({1.0}), 1, target) == std::vector{target},
           "constant input needs no clock conversion or extra steps");

    constexpr auto smooth = TimeInterpolation::kSmoothStep5;
    double accumulated = 0;
    for (int i = 0; i < 6000; ++i) accumulated += .001;
    DrivenMass mixed({TimeCurve{smooth, {{.1, 0}, {.2, 1}, {6, 1}}},
                      TimeCurve{smooth, {{.15, 0}, {accumulated, 0}}},
                      TimeCurve{smooth, {{3 * .05, 0}, {.15000000051, 0}}}});
    Expect(endpoints(mixed, 10, 7) ==
               std::vector{100000000 * 1e-9, 150000000 * 1e-9, 150000001 * 1e-9, 200000000 * 1e-9,
                           6000000000LL * 1e-9, 7.},
           "merge different tables by nanosecond while retaining adjacent ticks");

    DrivenMass close({TimeCurve{smooth, {{.2e-9, 0}, {.01, 0}, {target - .2e-9, 0}}},
                      TimeCurve{smooth, {{.01 + .2e-9, 0}, {target + .2e-9, 0}}}});
    constexpr double h = .01 - .2e-9;
    Expect(endpoints(close, h, target) == std::vector{h, .01, .01 + h, .01 + 2 * h, target},
           "a step in the same nanosecond must still finish at the selected bound");
    auto state = close.system->CreateDefaultRuntimeContext(0);
    auto limited = Make(close, *state, Settings(recipe, close, 1, 1));
    Throws<Failure>([&] { limited->AdvanceTo(target); }, "stops share one public step budget");
    Expect(state->time_seconds() == 0, "a budget failure cannot publish an intermediate stop");
    limited->SynchronizeAfterAcceptedContextChange();
    limited->AdvanceTo(.01);
    limited->AdvanceTo(target);
    Expect(state->time_seconds() == target, "a coincident control endpoint is not repeated");
}

void CheckTruncatedGrid(Recipe recipe) {
    DrivenMass ramp({TimeCurve{TimeInterpolation::kNaturalCubic, {{0, 0}, {1, 1}}},
                     TimeCurve{TimeInterpolation::kSmoothStep5, {{.1875, 0}, {1, 0}}}});
    auto state = ramp.system->CreateDefaultRuntimeContext(0);
    auto advance = Make(ramp, *state, Settings(recipe, ramp, .125));
    std::vector<double> steps;
    const auto samples = advance->AdvanceToWithDenseStateSamples(
        .4375, std::array{0., .4375}, [&](double t) { steps.push_back(t); });
    Expect(steps == std::vector{.125, .1875, .3125, .4375}, "grid resumes at the short step");
    // For a(t) = t, Zhai uses the left acceleration on the first three unequal steps.
    const double zhai = .0625 * .125 + .125 * .1875 + .125 * (.3125 + .0625);
    Near(samples(10, 1), recipe == Recipe::kZhai ? zhai : .4375 * .4375 / 2,
         1e-14, "the first full step after a shortened step uses the starting formula");
}

void CheckDenseFactoryTransaction(Recipe recipe) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    auto plain = fixture.system->CreateDefaultRuntimeContext(0.0);
    const auto initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    fixture.system->SetContinuousState(*plain, initial);
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.125));
    auto plain_advancer = Make(fixture, *plain, Settings(recipe, fixture, 0.125));
    const std::array times{0.0, 0.03125, 0.125, 0.1875, 0.25};
    const Eigen::MatrixXd samples = advancer->AdvanceToWithDenseStateSamples(0.25, times);
    plain_advancer->AdvanceTo(0.25);
    Expect(samples.rows() == 3 && samples.cols() == 5 &&
               samples.col(0) == initial && samples.col(4) == Physical(fixture, *accepted) &&
               Physical(fixture, *accepted) == Physical(fixture, *plain) &&
               accepted->time_seconds() == 0.25,
           "dense matrix endpoints and accepted physical state form one transaction");
    Near((samples.col(1) - (0.75 * initial + 0.25 * samples.col(2))).norm(), 0.0, 2e-15,
         "dense interior uses the enclosing physical endpoint interval");
    Near((samples.col(3) - 0.5 * (samples.col(2) + samples.col(4))).norm(), 0.0, 2e-15,
         "dense samples straddling numerical intervals use local linear interpolation");
    Expect(advancer->integration_statistics().successful_internal_step_count == 2 &&
               plain_advancer->integration_statistics().successful_internal_step_count == 2,
           "sample times do not become numerical stops or change Zhai history");
}

void CheckInvalidCalls(Recipe recipe) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    const auto initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    for (double h : {0.0, -0.125, std::numeric_limits<double>::infinity()}) {
        Throws([&] { static_cast<void>(Make(fixture, *accepted, Settings(recipe, fixture, h))); },
               "factory must validate the explicit mechanical nominal step");
    }
    Throws([&] { static_cast<void>(Make(fixture, *accepted, Settings(recipe, fixture, 0.125, 0))); },
           "zero public execution budget is invalid configuration");
    if (recipe == Recipe::kNewmark) {
        auto invalid = Settings(recipe, fixture, 0.125);
        std::get<NewmarkConfiguration>(invalid.method).nonlinear_solver
            .translation->position_correction = 0.0;
        Throws([&] { static_cast<void>(Make(fixture, *accepted, invalid)); },
               "Newmark factory validates dimensional scalar scales");
    }
    Unchanged(fixture, *accepted, 0.0, initial, "invalid factory configuration cannot alter accepted state");
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.125));
    Throws([&] { advancer->AdvanceTo(-0.1); }, "past target is invalid");
    Throws([&] { advancer->AdvanceTo(std::numeric_limits<double>::quiet_NaN()); },
           "non-finite target is invalid");
    Throws([&] {
        const std::array times{0.0, 0.0625, 0.0625, 0.125};
        static_cast<void>(advancer->AdvanceToWithDenseStateSamples(0.125, times));
    }, "duplicate dense time is invalid before backend entry");
    advancer->AdvanceTo(0.0);
    const std::array same_time{0.0};
    const auto sample = advancer->AdvanceToWithDenseStateSamples(0.0, same_time);
    Expect(sample.cols() == 1 && sample.col(0) == initial, "same-time dense request preserves exact state");
    CheckResetStatistics(*advancer);
    advancer->AdvanceTo(0.125);
    Expect(accepted->time_seconds() == 0.125,
           "invalid public arguments leave the existing backend usable");
}

void CheckBudgetFailure(Recipe recipe, bool dense) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    const auto initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.125, 2));
    bool exhausted = false;
    try {
        if (dense) {
            const std::array times{0.0, 0.0625, 0.25, 0.5};
            static_cast<void>(advancer->AdvanceToWithDenseStateSamples(0.5, times));
        } else {
            advancer->AdvanceTo(0.5);
        }
    } catch (const Failure& error) {
        exhausted = error.reason() == Failure::Reason::kAdvanceWorkBudgetExhausted;
    }
    Expect(exhausted, "bounded public advance exposes the numerical work-budget failure reason");
    Unchanged(fixture, *accepted, 0.0, initial,
              "public failure cannot commit any previously successful internal endpoint");
    const auto failed_statistics = advancer->integration_statistics();
    Expect(failed_statistics.successful_internal_step_count == 2 &&
               failed_statistics.right_hand_side_evaluation_count >= 3,
           "failed public transaction retains all work performed by successful private steps");
    Throws<std::logic_error>([&] { advancer->AdvanceTo(0.0); },
                             "same-time advance is blocked after numerical failure");
    Throws<std::logic_error>([&] { advancer->AdvanceTo(0.125); },
                             "positive advance is blocked until synchronization");
    Expect(advancer->integration_statistics().successful_internal_step_count == 2,
           "blocked calls must not enter the backend");
    advancer->SynchronizeAfterAcceptedContextChange();
    CheckResetStatistics(*advancer);
    Unchanged(fixture, *accepted, 0.0, initial, "synchronization preserves the rollback endpoint");
    advancer->AdvanceTo(0.25);  // Exactly the allowed two steps must succeed.
    Expect(accepted->time_seconds() == 0.25 &&
               advancer->integration_statistics().successful_internal_step_count == 2,
           "synchronization restores the accepted state and resets numerical history");
}

Eigen::Vector3d OneStep(Recipe recipe, const Eigen::Vector3d& state,
                        double h, double damping, double nominal_force) {
    Eigen::Matrix3d matrix;
    matrix << 0.0, 1.0, 0.0, 0.0, -damping, -1.0, 0.0, 4.0, -2.0;
    const Eigen::Vector3d input(0.0, -nominal_force, 0.0);
    if (recipe == Recipe::kNewmark) {
        return (Eigen::Matrix3d::Identity() - 0.5 * h * matrix).fullPivLu().solve(
            (Eigen::Matrix3d::Identity() + 0.5 * h * matrix) * state + h * input);
    }
    const Eigen::Vector3d derivative = matrix * state + input;
    Eigen::Vector3d result = state + h * derivative;
    result[0] += 0.5 * h * h * derivative[1];
    return result;
}

void CheckContextLocalSynchronization(Recipe recipe) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(1.0);
    auto unrelated = fixture.system->CreateDefaultRuntimeContext(1.0);
    const Eigen::Vector3d initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    fixture.system->SetContinuousState(*unrelated, initial);
    const auto component = fixture.system->GetMultibodyComponentView(
        *accepted, fixture.system->multibody_component());
    const auto nominal = fixture.system->GetTranslationalSpringDamperIndexByName("nominal_slot");
    fixture.model.SetPrismaticJointDampingCoefficient(&component.context(), fixture.joint, 0.6);
    fixture.system->SetNominalForce(*accepted, nominal, {1.2, 0.0, 0.0});
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.125));
    // Later accepted-context edits must remain invisible to the private trial
    // until explicit synchronization, including the first RHS cached at construction.
    fixture.model.SetPrismaticJointDampingCoefficient(&component.context(), fixture.joint, 1.4);
    fixture.system->SetNominalForce(*accepted, nominal, {-0.7, 0.0, 0.0});
    advancer->AdvanceTo(1.125);
    Near((Physical(fixture, *accepted) - OneStep(recipe, initial, 0.125, 0.6, 1.2)).norm(),
         0.0, 3e-11, "factory imports construction-time damping and nominal force only");

    fixture.system->SetTimeAndContinuousState(*accepted, 1.125, initial);
    advancer->SynchronizeAfterAcceptedContextChange();
    Unchanged(fixture, *accepted, 1.125, initial,
              "explicit input synchronization does not advance or rewrite accepted state");
    CheckResetStatistics(*advancer);
    advancer->AdvanceTo(1.25);
    Near((Physical(fixture, *accepted) - OneStep(recipe, initial, 0.125, 1.4, -0.7)).norm(),
         0.0, 3e-11, "explicit synchronization refreshes state, damping and nominal held force");
    Unchanged(fixture, *unrelated, 1.0, initial,
              "factory trials and synchronization leave another runtime context untouched");
    Expect(unrelated->nominal_forces().isZero(), "input synchronization is runtime-context local");
}

void CheckRpyFailureTransaction(Recipe recipe) {
    BallRpyFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    Eigen::VectorXd initial(6);
    initial << 0.0, std::numbers::pi / 2.0 - 0.02, 0.0, 0.0, 1.0, 0.0;
    fixture.system->SetContinuousState(*accepted, initial);
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 0.02));
    std::string diagnostic;
    try {
        advancer->AdvanceTo(0.02);
    } catch (const Failure&) {
        throw std::runtime_error("a real RPY domain callback exception was replaced by a numerical reason");
    } catch (const std::exception& error) {
        diagnostic = error.what();
    }
    Expect(diagnostic.find("singular") != std::string::npos,
           "the true coordinate callback refuses an endpoint at RPY gimbal lock");
    Unchanged(fixture, *accepted, 0.0, initial, "RPY endpoint failure leaves accepted q and physical v intact");
    Expect(advancer->integration_statistics().successful_internal_step_count == 0 &&
               advancer->integration_statistics().right_hand_side_evaluation_count ==
                   (recipe == Recipe::kNewmark ? 2 : 1),
           "RPY failure records the attempted Newmark RHS or Zhai pre-RHS projection without accepting a step");
    Throws<std::logic_error>([&] { advancer->AdvanceTo(0.01); },
                             "real callback failure blocks retry until explicit synchronization");
    const auto regular = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, regular);
    advancer->SynchronizeAfterAcceptedContextChange();
    CheckResetStatistics(*advancer);
    advancer->AdvanceTo(0.01);
    Expect(accepted->time_seconds() == 0.01, "synchronization recovers from the RPY callback failure");
}

void CheckNewmarkRealRecovery() {
    SliderMaxwellFixture fixture;
    const auto initial = fixture.ExactPhysicalState(0.0);
    const int nz = fixture.system->internal_state_range().size();
    auto configuration = orvd::integrators::test::NewmarkSettings(0.125, nz, 0.01);
    configuration.nonlinear_solver.maximum_iterations = 1;
    configuration.nonlinear_solver.translation->acceleration_residual = 1e-7;
    configuration.nonlinear_solver.internal_state_residual_scales.setConstant(1e-7);
    auto trial = fixture.system->CreateDefaultRuntimeContext(0.0);
    orvd::integrators::internal::SystemCoordinateProblem problem(
        *fixture.system, *fixture.plan, *trial, NoCallTimeAppliedForces{});
    orvd::integrators::internal::NewmarkContinuousStateAdvancer adapter(problem, 0.0, initial, configuration);
    Eigen::Matrix3d a;
    a << 0, 1, 0, 0, 0, -1, 0, 4, -2;
    Eigen::VectorXd expected = initial;
    Eigen::VectorXd endpoint(3);
    std::uint64_t steps = 0;
    while (adapter.current_time_seconds() < 0.25) {
        Expect(++steps < 100, "real recovery must finish the short window");
        const auto step = adapter.AdvanceOneInternalStepToward(0.25, endpoint);
        const double h = step.end_time_seconds - step.start_time_seconds;
        expected = (Eigen::Matrix3d::Identity() - 0.5 * h * a).fullPivLu().solve(
            (Eigen::Matrix3d::Identity() + 0.5 * h * a) * expected).eval();
        Expect((endpoint - expected).lpNorm<Eigen::Infinity>() < 1e-8,
               "each recovered physical endpoint satisfies the independent trapezoidal solution");
        Expect(adapter.integration_statistics().successful_internal_step_count == steps,
               "every real recovery call publishes exactly one substep");
    }
    const auto direct_work = adapter.integration_statistics();
    Expect(direct_work.nonlinear_solver_convergence_failure_count > 0 && steps > 2,
           "the real coupled solve must actually reject and reduce H");
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    auto advancer = Make(fixture, *accepted, Configuration{configuration, 100});
    advancer->AdvanceTo(0.25);
    Expect((Physical(fixture, *accepted).array() == endpoint.array()).all(),
           "the public factory publishes the same recovered trajectory as the real adapter");
    const auto work = advancer->integration_statistics();
    Expect(work.successful_internal_step_count == steps &&
               work.right_hand_side_evaluation_count == direct_work.right_hand_side_evaluation_count &&
               work.linear_solver_right_hand_side_evaluation_count == direct_work.linear_solver_right_hand_side_evaluation_count &&
               work.nonlinear_solver_convergence_failure_count == direct_work.nonlinear_solver_convergence_failure_count,
           "the public transaction retains all accepted and rejected work");
    auto sampled_context = fixture.system->CreateDefaultRuntimeContext(0.0);
    fixture.system->SetContinuousState(*sampled_context, initial);
    auto sampled = Make(fixture, *sampled_context, Configuration{configuration, 100});
    const std::array<double, 5> sample_times{0.0, 0.031, 0.09, 0.17, 0.25};
    const auto samples = sampled->AdvanceToWithDenseStateSamples(0.25, sample_times);
    const auto sampled_work = sampled->integration_statistics();
    Expect(samples.cols() == 5 && (Physical(fixture, *sampled_context).array() == endpoint.array()).all() &&
               sampled_work.successful_internal_step_count == steps &&
               sampled_work.right_hand_side_evaluation_count == work.right_hand_side_evaluation_count &&
               sampled_work.linear_solver_right_hand_side_evaluation_count == work.linear_solver_right_hand_side_evaluation_count &&
               sampled_work.nonlinear_solver_convergence_failure_count == work.nonlinear_solver_convergence_failure_count,
           "dense sampling cannot change the recovered trajectory or its work");
    // Synchronization rebuilds the real derivative/scale epoch. Replaying the
    // original input must repeat the original nominal-first recovery path.
    fixture.system->SetTimeAndContinuousState(*accepted, 0.0, initial);
    advancer->SynchronizeAfterAcceptedContextChange();
    advancer->AdvanceTo(0.25);
    Expect((Physical(fixture, *accepted).array() == endpoint.array()).all() &&
               advancer->integration_statistics().right_hand_side_evaluation_count == work.right_hand_side_evaluation_count &&
               advancer->integration_statistics().nonlinear_solver_convergence_failure_count == work.nonlinear_solver_convergence_failure_count,
           "successful synchronization reconstructs the same real recovery path and costs");

    auto limited_context = fixture.system->CreateDefaultRuntimeContext(0.0);
    fixture.system->SetContinuousState(*limited_context, initial);
    auto limited = Make(fixture, *limited_context, Configuration{configuration, 1});
    bool budget = false;
    try { limited->AdvanceTo(0.25); }
    catch (const Failure& failure) { budget = failure.reason() == Failure::Reason::kAdvanceWorkBudgetExhausted; }
    Expect(budget && limited->integration_statistics().successful_internal_step_count == 1 &&
               limited->integration_statistics().nonlinear_solver_convergence_failure_count > 0,
           "budget counts successful substeps while retaining rejected costs");
    Unchanged(fixture, *limited_context, 0.0, initial, "budget failure cannot commit the recovered intermediate state");
}

void CheckNewmarkFailureClassification() {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    const auto initial = fixture.ExactPhysicalState(0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    auto settings = Settings(Recipe::kNewmark, fixture, 0.125);
    std::get<NewmarkConfiguration>(settings.method).nonlinear_solver.maximum_iterations = 1;
    auto advancer = Make(fixture, *accepted, settings);
    bool exhausted = false;
    try {
        advancer->AdvanceTo(0.125);
    } catch (const Failure& error) {
        exhausted = error.reason() == Failure::Reason::kRepeatedNonlinearConvergenceFailure;
    }
    Expect(exhausted, "exhausting the bounded retries reports repeated nonlinear failure");
    Unchanged(fixture, *accepted, 0.0, initial, "Newmark solve failure cannot commit a candidate endpoint");
    const auto statistics = advancer->integration_statistics();
    Expect(statistics.successful_internal_step_count == 0 &&
               statistics.nonlinear_solver_iteration_count == 11 &&
               statistics.nonlinear_solver_convergence_failure_count == 11 &&
               statistics.linear_solver_right_hand_side_evaluation_count == 22,
           "all eleven attempted steps down to H/1024 remain observable");
    Throws<std::logic_error>([&] { advancer->AdvanceTo(0.01); },
                             "Newton failure blocks the system advancer");
}

void CheckNonFiniteStateClassification(Recipe recipe) {
    SliderMaxwellFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    // The initial RHS is finite (g=4v); the requested step overflows the
    // candidate q/z arithmetic before an endpoint can be accepted.
    const Eigen::Vector3d initial(0.0, std::numeric_limits<double>::max() / 16.0, 0.0);
    fixture.system->SetContinuousState(*accepted, initial);
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, 32.0));
    bool refused = false;
    try {
        advancer->AdvanceTo(32.0);
    } catch (const Failure& error) {
        refused = error.reason() == Failure::Reason::kNonFiniteState;
    }
    Expect(refused, "non-finite coordinate candidate has the dedicated public numerical reason");
    Unchanged(fixture, *accepted, 0.0, initial, "non-finite candidates do not leak into accepted state");
    Expect(advancer->integration_statistics().successful_internal_step_count == 0,
           "overflowing trial cannot count as a successful internal step");
}

void CheckNonFiniteBaseline() {
    using orvd::integrators::internal::SystemDerivativeBatch;
    SliderMaxwellFixture fixture;
    const auto& system = *fixture.system;
    const auto source = system.CreateDefaultRuntimeContext(0.0);
    const auto worker = [&] {
        auto context = system.CreateFiniteDifferenceRuntimeContext(0.0);
        auto rhs = std::make_unique<orvd::integrators::SystemRhsBridge>(
            system, *fixture.plan, *context, NoCallTimeAppliedForces{});
        return SystemDerivativeBatch::Worker{std::move(context), std::move(rhs)};
    };
    std::vector<SystemDerivativeBatch::Worker> workers;
    workers.push_back(worker());
    SystemDerivativeBatch batch(system, *fixture.plan, *source, std::move(workers), worker());
    Eigen::MatrixXd output = Eigen::MatrixXd::Ones(3, 2);
    const auto result = batch.Evaluate(0.5, Eigen::Vector3d(0, 0, 1e308),
                                       Eigen::MatrixXd::Zero(3, 2), output);
    Expect(result.baseline_failure && result.attempted_right_hand_side_evaluation_count == 1 &&
               result.failures.empty() && output.isOnes(),
           "no column may run after a non-finite independent baseline");
    try {
        std::rethrow_exception(result.baseline_failure);
    } catch (const Failure& failure) {
        Expect(std::string_view(failure.what()).contains("Jacobian=yes"),
               "the separate baseline is part of the Jacobian");
    }
}

void CheckNonFiniteDerivative(Recipe recipe, int cores, bool jacobian,
                              orvd::integrators::BdfJacobianIncrementRule rule =
                                  orvd::integrators::BdfJacobianIncrementRule::kCvode) {
    // The light slider's damping force is finite but its acceleration overflows
    // at nonzero speed. The second slider makes the Newton residual nonzero
    // even when the light slider moves only in a perturbed column.
    SystemFixture fixture;
    auto& model = fixture.model;
    const auto light = model.AddRigidBody("light", Inertia(1e-80));
    const auto slide = model.AddPrismaticJoint("slide", model.world_frame(),
        model.body_frame(light), Eigen::Vector3d::UnitZ(), 1e300);
    const auto other = model.AddRigidBody("other", Inertia());
    model.AddPrismaticJoint("drive", model.world_frame(), model.body_frame(other),
                            Eigen::Vector3d::UnitX(), 1.0);
    const bool coordinate = recipe == Recipe::kNewmark || recipe == Recipe::kZhai;
    fixture.Finish({}, coordinate && !jacobian ? -1.0 : 0.0);
    auto& system = *fixture.system;
    auto accepted = system.CreateDefaultRuntimeContext(0.25);
    accepted->SetCoreCount(cores);
    auto initial = fixture.DefaultPhysicalState();
    const int row = system.generalized_velocities_state_range().start() +
                    model.GetJointVelocityRange(slide).start();
    initial.tail(2).setOnes();
    if (coordinate || jacobian) initial[row] = 0.0;
    system.SetContinuousState(*accepted, initial);
    auto config = coordinate ? Settings(recipe, fixture, 0.125)
        : Configuration{orvd::integrators::test::OdeMethod(
              recipe, {1e-6, Eigen::Vector4d::Constant(1e-8)})};
    std::visit([&](auto& method) {
        if constexpr (requires { method.jacobian_increment_rule; }) method.jacobian_increment_rule = rule;
    }, config.method);
    auto advancer = Make(fixture, *accepted, std::move(config));
    try {
        advancer->AdvanceTo(0.375);
        throw std::runtime_error("accepted a non-finite acceleration");
    } catch (const Failure& failure) {
        const std::string message = failure.what();
        Expect(failure.reason() == Failure::Reason::kNonFiniteRightHandSide &&
                   failure.backend_code() == 0 &&
                   message.contains("derivative[" + std::to_string(row) + "]") &&
                   message.contains("joint 'slide' linear acceleration") &&
                   message.contains(jacobian ? "Jacobian=yes" : "Jacobian=no") &&
                   message.contains(coordinate && !jacobian ? "=+inf" : "=-inf"),
               "wrong failed derivative or evaluation purpose: " + message);
        if (coordinate || !jacobian || recipe == Recipe::kRadau5) {
            Expect(message.contains(coordinate ? "t=0.375 s" : "t=0.25 s"),
                   "diagnostic should report the trial time");
        }
    }
    Unchanged(fixture, *accepted, 0.25, initial, "failed derivative published a trial");
    const auto work = advancer->integration_statistics();
    const bool parallel = work.requested_dense_finite_difference_jacobian_worker_count > 1;
    const int failed_column = model.GetJointVelocityRange(slide).start() + (coordinate ? 0 : 2);
    const int tried = parallel ? (coordinate ? 2 : 4) : failed_column + 1;
    Expect(work.successful_internal_step_count == 0 && work.jacobian_evaluation_count == jacobian &&
               work.linear_solver_right_hand_side_evaluation_count ==
                   static_cast<std::uint64_t>(jacobian ? tried : 0),
           "derivative failure reported in the wrong phase");
    Throws<std::logic_error>([&] { advancer->AdvanceTo(0.375); },
                             "failed derivative allowed advance before synchronization");
    const auto component = system.GetMultibodyComponentView(*accepted, system.multibody_component());
    model.SetPrismaticJointDampingCoefficient(&component.context(), slide, 0.0);
    advancer->SynchronizeAfterAcceptedContextChange();
    advancer->AdvanceTo(0.375);
    Expect(accepted->time_seconds() == 0.375, "failed derivative prevented recovery");
}

template <class Fixture>
Eigen::VectorXd Integrate(Recipe recipe, Fixture& fixture, double end, int steps) {
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    fixture.system->SetContinuousState(*accepted, fixture.ExactPhysicalState(0.0));
    auto advancer = Make(fixture, *accepted, Settings(recipe, fixture, end / steps));
    advancer->AdvanceTo(end);
    Expect(accepted->time_seconds() == end &&
               advancer->integration_statistics().successful_internal_step_count ==
                   static_cast<std::uint64_t>(steps),
           "factory stop schedule must retain the requested fixed refinement grid");
    return Physical(fixture, *accepted);
}

void CheckOrders(const std::vector<double>& errors, const std::string& label) {
    Expect(errors.size() == 4, "four fixed refinement grids are required");
    for (std::size_t level = 2; level < errors.size(); ++level) {
        const double order = std::log2(errors[level - 1] / errors[level]);
        Expect(std::isfinite(order) && order >= 1.8 && order <= 2.2,
               label + ": observed order=" + std::to_string(order));
    }
}

void CheckZhaiPeriodicRestart() {
    SystemFixture oscillator;
    auto& model = oscillator.model;
    const auto mass = model.AddRigidBody("mass", Inertia());
    const auto frame = model.body_frame(mass);
    model.AddPrismaticJoint("slide", model.world_frame(), frame, Eigen::Vector3d::UnitX(), 0.0);
    orvd::forces::VehicleForceElementCollection elements;
    elements.translational_spring_dampers.push_back(
        {"spring", {model.world_frame()}, {frame}, Eigen::Vector3d::UnitX(), Eigen::Vector3d::Zero()});
    oscillator.Finish(std::move(elements));

    // q'' = -q. Each column starts with empty history. At h = 1 the physical
    // state (q,v) is also the dimensionless state (q,hv).
    auto state = oscillator.system->CreateDefaultRuntimeContext(0.0);
    const auto start = [&](const Eigen::Vector2d& initial, double h) {
        oscillator.system->SetTimeAndContinuousState(*state, 0.0, initial);
        return Make(oscillator, *state, Settings(Recipe::kZhai, oscillator, h));
    };
    for (const int steps : {1, 3, 6}) {
        Eigen::Matrix2d period;
        for (int column = 0; column < 2; ++column) {
            auto advancer = start(Eigen::Vector2d::Unit(column), 1.0);
            advancer->AdvanceTo(steps);
            period.col(column) = Physical(oscillator, *state);
        }
        Near(period.determinant(), 1.5, 1e-14, "one startup per period expands phase area");
        if (steps == 3) {
            Eigen::Matrix2d expected;
            expected << -1, 0, -0.25, -1.5;
            Near((period - expected).norm(), 0, 1e-14, "three-step Zhai period matrix");
        }
    }
    const Eigen::Vector2d initial(0, 1);
    {
        auto advancer = start(initial, 1.0);
        const auto samples = advancer->AdvanceToWithDenseStateSamples(6, std::array{0., 3., 6.});
        Expect(samples.col(2) == Eigen::Vector2d(0, 1.5), "sampling must preserve Zhai history");
    }
    for (bool restart : {false, true}) {
        auto advancer = start(initial, 1.0);
        advancer->AdvanceTo(3);
        if (restart) advancer->SynchronizeAfterAcceptedContextChange();
        advancer->AdvanceTo(6);
        Expect(Physical(oscillator, *state) == Eigen::Vector2d(0, restart ? 2.25 : 1.5),
               "only explicit synchronization may restart equal steps");
    }

    // Fixed event times and horizon, refining only the integration grid.
    std::vector<double> errors;
    for (int steps : {16, 32, 64, 128}) {
        auto advancer = start(initial, 0.5 / steps);
        for (int i = 1; i <= 4; ++i) {
            advancer->AdvanceTo(0.5 * i);
            if (i < 4) advancer->SynchronizeAfterAcceptedContextChange();
        }
        errors.push_back((Physical(oscillator, *state) - Eigen::Vector2d(std::sin(2.), std::cos(2.))).norm());
    }
    CheckOrders(errors, "periodically restarted Zhai oscillator");
}

void CheckRealFactoryConvergence(Recipe recipe, const std::string& name) {
    constexpr double end = 1.0;
    FreeTopFixture top;
    BallRpyFixture ball;
    SliderMaxwellFixture slider;
    std::vector<double> top_angles, top_velocities, ball_angles, ball_velocities;
    std::array<std::vector<double>, 3> maxwell_errors;
    for (const int steps : {32, 64, 128, 256}) {
        const auto top_result = Integrate(recipe, top, end, steps);
        const auto top_exact = top.ExactPhysicalState(end);
        const auto qr = top.model.GetFreeBodyPositionRange(top.body);
        const auto vr = top.system->generalized_velocities_state_range();
        top_angles.push_back(AngleError(QuaternionRotation(top_result.segment<4>(qr.start())),
                                       top.ExactRotation(end)));
        top_velocities.push_back((top_result.segment(vr.start(), vr.size()) -
                                  top_exact.segment(vr.start(), vr.size())).norm());
        Near(top_result.segment<4>(qr.start()).norm(), 1.7, 3e-14,
             name + " free rigid body retains non-unit initial quaternion norm");
        Near((top_result.segment<3>(qr.start() + 4) - top_exact.segment<3>(qr.start() + 4)).norm(),
             0.0, 2e-12, name + " exact free-body translation");

        const auto ball_result = Integrate(recipe, ball, end, steps);
        ball_angles.push_back(AngleError(RpyRotation(ball_result.head<3>()), ball.ExactRotation(end)));
        ball_velocities.push_back((ball_result.tail<3>() - ball.world_omega).norm());

        const auto maxwell_result = Integrate(recipe, slider, end, steps);
        const auto maxwell_exact = slider.ExactPhysicalState(end);
        for (int component = 0; component < 3; ++component) {
            maxwell_errors[component].push_back(std::abs(maxwell_result[component] -
                                                       maxwell_exact[component]));
        }
        Expect(std::abs(maxwell_result[0] - 0.2) > 0.1,
               "Maxwell factory qualification includes real mechanical displacement");
    }
    CheckOrders(top_angles, name + " factory free-top attitude");
    CheckOrders(top_velocities, name + " factory free-top physical velocity");
    CheckOrders(ball_angles, name + " factory Ball-RPY attitude");
    CheckOrders(ball_velocities, name + " factory Ball-RPY physical angular velocity");
    CheckOrders(maxwell_errors[0], name + " factory moving Maxwell position");
    CheckOrders(maxwell_errors[1], name + " factory moving Maxwell velocity");
    CheckOrders(maxwell_errors[2], name + " factory moving Maxwell force");
}

void CheckReplacedQuaternionReference(Recipe recipe) {
    FreeTopFixture fixture;
    auto accepted = fixture.system->CreateDefaultRuntimeContext(0.0);
    fixture.system->SetContinuousState(*accepted, fixture.ExactPhysicalState(0.0));
    const auto settings = Settings(recipe, fixture, 0.125);
    auto advancer = Make(fixture, *accepted, settings);
    advancer->AdvanceTo(0.125);
    auto changed = fixture.ExactPhysicalState(0.5);
    const auto qr = fixture.model.GetFreeBodyPositionRange(fixture.body);
    changed.segment<4>(qr.start()) *= -2.3 / 1.7;
    fixture.system->SetTimeAndContinuousState(*accepted, 0.5, changed);
    advancer->SynchronizeAfterAcceptedContextChange();
    if (const auto* input = std::get_if<NewmarkConfiguration>(&settings.method)) {
        const auto report = advancer->effective_settings();
        const auto& solver =
            std::get<orvd::integrators::EffectiveNewmarkSettings>(report.method).nonlinear_solver;
        const double norm = changed.segment<4>(qr.start()).norm();
        Expect(solver.position_correction_scales[qr.start()] ==
                   norm * input->nonlinear_solver.quaternion->position_correction,
               "Newmark reports the synchronized quaternion scale");
    }
    Unchanged(fixture, *accepted, 0.5, changed,
              "synchronization imports a different quaternion norm and sign without rewriting accepted data");
    CheckResetStatistics(*advancer);
    advancer->AdvanceTo(0.625);
    Near(Physical(fixture, *accepted).segment<4>(qr.start()).norm(), 2.3, 3e-14,
         "new successful synchronization replaces the core quaternion projection reference");
}

}  // namespace

int main() {
    try {
        CheckNonFiniteBaseline();
        for (const auto method : {Recipe::kCvodeBdf2, Recipe::kCvodeBdf5, Recipe::kRadau5,
                                  Recipe::kNewmark, Recipe::kZhai}) {
            CheckNonFiniteDerivative(method, 1, false);
            if (method != Recipe::kZhai) {
                for (int cores : {1, 4}) {
                    CheckNonFiniteDerivative(method, cores, true);
                    if (method == Recipe::kCvodeBdf2 || method == Recipe::kCvodeBdf5) {
                        CheckNonFiniteDerivative(method, cores, true,
                            orvd::integrators::BdfJacobianIncrementRule::kToleranceRatio);
                    }
                }
            }
        }
        CheckColumnCountLimitsWorkers();
        CheckNewmarkWorkers(FreeTopFixture{});
        CheckNewmarkWorkers(SliderMaxwellFixture{});
        for (const auto recipe : {Recipe::kNewmark, Recipe::kZhai}) {
            const std::string name = recipe == Recipe::kNewmark ? "Newmark" : "Zhai";
            CheckIdentityAndStepHistory(recipe);
            CheckStopClock(recipe);
            CheckTruncatedGrid(recipe);
            CheckPulse(recipe, .001);
            CheckPulse(recipe, .0005);
            CheckDenseFactoryTransaction(recipe);
            CheckInvalidCalls(recipe);
            CheckBudgetFailure(recipe, false);
            CheckBudgetFailure(recipe, true);
            CheckContextLocalSynchronization(recipe);
            CheckRpyFailureTransaction(recipe);
            CheckNonFiniteStateClassification(recipe);
            CheckRealFactoryConvergence(recipe, name);
            CheckReplacedQuaternionReference(recipe);
        }
        CheckNewmarkRealRecovery();
        for (auto method : {Recipe::kCvodeBdf2, Recipe::kCvodeBdf5, Recipe::kRadau5,
                            Recipe::kNewmark, Recipe::kZhai})
            CheckAlternatingCommands(method);
        CheckDrivenRotor({{.2, 0}, {.21, 1}});
        CheckDrivenRotor({{.2, 0}, {.25, 1}, {.3, 0}});
        CheckDrivenRotor({{.2, 0}, {.225, .5}, {.3, 1}});
        CheckDrivenRotor({{.10000000025, 0}, {.10099999975, 1}});
        for (auto method : {Recipe::kCvodeBdf5, Recipe::kCvodeBdf2})
            CheckDenseSamplesAcrossBdfStops(method);
        for (auto method : {Recipe::kCvodeBdf2, Recipe::kCvodeBdf5, Recipe::kRadau5})
            CheckPulse(method, 0);
        CheckNewmarkFailureClassification();
        CheckZhaiPeriodicRestart();
        VerifyBasicSystemHeldInputSynchronization();
        std::cout << "basic system continuous-state advancer checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "basic system continuous-state advancer: " << error.what() << '\n';
        return 1;
    }
}
