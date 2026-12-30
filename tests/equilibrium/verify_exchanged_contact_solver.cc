// A vehicle on a contact solver from outside. A spring under every wheel of GZ18 stands in
// for a contact theory and takes its wheels one by one or all at once: the start and the run
// both go through it, the moment of a patch reaches the wheel body with its power kept, and
// both ways of taking the wheels give the same forces to the last bit. Asked to observe, it
// tells more of each patch than its load, and keeps a detail where one is wanted: each
// wheel gets what was told of it, and nothing is solved that the context already holds.
// An integration that is asked tells how long its advances spent in the contact. Told to
// take finite differences by a method of its own, the solver has both ends of CVODE's
// differences solved by it, whatever the threads, and may take the wheels one by one there
// while it takes them all at once for its loads.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <omp.h>

#include "equilibrium/equilibrium_fixtures.h"
#include "integrators/system_integration_test_configuration.h"
#include "system_derivative_batch.h"
#include "orvd/integrators/system_rhs_bridge.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

namespace {

using namespace orvd::test;
namespace contact = orvd::wheel_rail_contact;

constexpr double kSpeed = 60.0 / 3.6;
constexpr double kRollingRadius = 0.5;
constexpr double kStiffness = 1e8;  // N for every metre of raise lost
constexpr double kReach = 1e-3;     // the raise at which the wheel leaves the rail
constexpr double kDrag = 2e3;       // N s/m against the wheel's sliding at the point
constexpr double kTwist = 30.0;     // N m s/rad against the wheel's turning
constexpr double kFailingSeconds = 1e-3;  // what a call takes that is told to fail
// What every spring bears more where the solver takes finite differences its own way; how
// long the runs last that compare the two ways, which is long enough for a second Jacobian;
// and how far a state may then lie from the plain run. Measured: 1.6e-8 with both ends of
// every difference from those springs, and 3.9e-5 or more with one end from each.
constexpr double kFiniteDifferenceSupport = 1e3;
constexpr double kPairedRunSeconds = 3e-3;
constexpr double kPairedAgreement = 1e-6;

// One patch at the rail datum.
class SpringSolver final : public contact::WheelRailContactSolver {
  public:
    explicit SpringSolver(bool takes_all_wheels_at_once)
        : takes_all_wheels_at_once_(takes_all_wheels_at_once) {}

    // Where it takes finite differences by a method of its own.
    struct FiniteDifferenceWorkspace final : Workspace {};

    bool TakesAllWheelsAtOnce() const override { return takes_all_wheels_at_once_; }
    std::unique_ptr<Workspace> CreateWorkspace() const override {
        return std::make_unique<Workspace>();
    }
    bool UsesDistinctFiniteDifferenceMethod() const override {
        return distinct_finite_differences;
    }
    std::unique_ptr<Workspace> CreateFiniteDifferenceWorkspace() const override {
        if (distinct_finite_differences) return std::make_unique<FiniteDifferenceWorkspace>();
        return CreateWorkspace();
    }
    bool TakesAllWheelsAtOnceForFiniteDifferences() const override {
        return takes_all_wheels_at_once_ && !finite_differences_one_by_one;
    }

    void Evaluate(std::span<const contact::WheelContactTask> wheels,
                  Workspace& workspace) const override {
        const bool differencing =
            dynamic_cast<const FiniteDifferenceWorkspace*>(&workspace) != nullptr;
        if (wheels.size() < fails_below_wheel_count) {
            const auto until = std::chrono::steady_clock::now() +
                               std::chrono::duration<double>(kFailingSeconds);
            while (std::chrono::steady_clock::now() < until) {}
            throw std::runtime_error("the spring solver was told to fail");
        }
        const std::scoped_lock lock(mutex_);
        ++calls;
        if (differencing) finite_difference_solves += static_cast<int>(wheels.size());
        auto& largest = differencing ? largest_finite_difference_call : largest_load_call;
        largest = std::max(largest, wheels.size());
        powers.clear();
        for (const auto& task : wheels) {
            const auto& wheel = task.input->wheel;
            const double support =
                kStiffness * (kReach - task.input->pose.vertical_raise_meters) +
                (differencing ? finite_difference_support_newtons : 0.0);
            *task.load = {};
            powers.push_back(0.0);
            if (!(support > 0.0)) continue;
            auto& patch = task.load->patches[0];
            patch.point_meters = task.input->rail_frame.origin_track_meters;
            const Vector3d sliding =
                wheel.origin_velocity_track_meters_per_second +
                wheel.angular_velocity_track_radians_per_second.cross(patch.point_meters -
                                                                      wheel.origin_track_meters);
            patch.rail_on_wheel.force_newtons = {-kDrag * sliding.x(), -kDrag * sliding.y(),
                                                 -support};
            patch.rail_on_wheel.moment_newton_meters =
                -kTwist * wheel.angular_velocity_track_radians_per_second;
            patch.normal_force_newtons = support;
            task.load->patch_count = 1;
            powers.back() = patch.rail_on_wheel.force_newtons.dot(sliding) +
                            patch.rail_on_wheel.moment_newton_meters.dot(
                                wheel.angular_velocity_track_radians_per_second);
        }
    }

    double CalcEffectiveRollingRadius(contact::WheelSide, const contact::WheelRailContactInput&,
                                      Workspace&) const override {
        ++radii;
        return kRollingRadius;
    }

    // Of each patch: where its rail datum lies sideways, its drag, and its twisting moment.
    std::span<const contact::PatchObservationColumn> PatchObservationColumns() const override {
        static constexpr contact::PatchObservationColumn columns[]{
            {"rail_datum_lateral_meters", "m"},     {"drag_force_x_newtons", "N"},
            {"drag_force_y_newtons", "N"},          {"twist_moment_x_newton_metres", "N·m"},
            {"twist_moment_y_newton_metres", "N·m"}, {"twist_moment_z_newton_metres", "N·m"}};
        return columns;
    }

    void EvaluateAndObserve(std::span<const contact::WheelContactTask> wheels,
                            std::span<contact::WheelContactObservation* const> observations,
                            Workspace& workspace) const override {
        Evaluate(wheels, workspace);
        for (std::size_t i = 0; i < wheels.size(); ++i) {
            auto& given = *observations[i];
            for (std::size_t slot = 0; slot < wheels[i].load->patch_count; ++slot) {
                const auto& patch = wheels[i].load->patches[slot];
                const auto& wrench = patch.rail_on_wheel;
                given.patch_values.insert(
                    given.patch_values.end(),
                    {patch.point_meters.y(), wrench.force_newtons.x(), wrench.force_newtons.y(),
                     wrench.moment_newton_meters.x(), wrench.moment_newton_meters.y(),
                     wrench.moment_newton_meters.z()});
            }
            if (given.detail_wanted) given.detail = std::make_shared<contact::WheelContactDetail>();
        }
    }

    // How often it was asked, and the power its loads of the last call put into their wheels.
    mutable int calls{0};
    mutable int radii{0};
    mutable std::vector<double> powers;
    // A call for fewer wheels than this takes kFailingSeconds and fails.
    std::size_t fails_below_wheel_count{0};
    // Told so before an integration is made, the solver takes finite differences by a method
    // of its own: in the workspaces for them every spring bears this much more.
    bool distinct_finite_differences{false};
    double finite_difference_support_newtons{0.0};
    // Told so too, it takes the wheels one by one in those workspaces whatever it does for
    // its loads.
    bool finite_differences_one_by_one{false};
    // The wheels solved in those workspaces, and the most wheels a call had there and in the
    // workspaces for loads.
    mutable int finite_difference_solves{0};
    mutable std::size_t largest_finite_difference_call{0};
    mutable std::size_t largest_load_call{0};

  private:
    bool takes_all_wheels_at_once_;
    mutable std::mutex mutex_;
};

struct ContactForces {
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches;
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> wheels;
};

bool Same(const Vector3d& a, const Vector3d& b) { return (a.array() == b.array()).all(); }

bool Same(const ContactForces& a, const ContactForces& b) {
    for (std::size_t i = 0; i < a.wrenches.size(); ++i) {
        const auto& patch = a.wheels[i].patches[0];
        const auto& other = b.wheels[i].patches[0];
        if (!(Same(a.wrenches[i].force_newtons, b.wrenches[i].force_newtons) &&
              Same(a.wrenches[i].torque_about_point_newton_metres,
                   b.wrenches[i].torque_about_point_newton_metres) &&
              a.wheels[i].contact_patch_count == b.wheels[i].contact_patch_count &&
              Same(patch.contact_point_in_carrier_track_frame_meters,
                   other.contact_point_in_carrier_track_frame_meters) &&
              Same(patch.force_on_wheel_in_carrier_track_frame_newtons,
                   other.force_on_wheel_in_carrier_track_frame_newtons) &&
              patch.normal_force_newtons == other.normal_force_newtons))
            return false;
    }
    return true;
}

// An integration times the wheel-rail contact where it is asked to, and then only what its
// advances evaluate. Zhai's method evaluates the contact as it is made and as it is
// synchronized, and has no parallel Jacobian. CVODE has one: the seconds of its workers lie
// within their batches, and the batches and the trial context's contact within the advance.
// An evaluation that fails counts for the time it took.
void CheckContactTimings(const cfg::AssembledVehicleSystem& assembled,
                         orvd::system_assembly::SystemRuntimeContext& context,
                         SpringSolver& solver, const std::string& name) {
    namespace integrators = orvd::integrators;
    using orvd::vehicle_simulation::VehicleIntegration;
    const auto integrate = [&](integrators::SystemIntegrationMethodConfiguration method, bool timed) {
        integrators::SystemIntegrationConfiguration configuration{std::move(method)};
        configuration.times_wheel_rail_contact = timed;
        return std::make_unique<VehicleIntegration>(
            std::move(configuration), assembled, context, context.time_seconds() + 1.0,
            [](const orvd::vehicle_simulation::IntegrationFailure&) {});
    };
    const auto advance = [&](VehicleIntegration& integration, double duration) {
        const std::array<double, 2> times{context.time_seconds(), context.time_seconds() + duration};
        (void)integration.Advance(times[1], times);
    };
    const integrators::CvodeBdf2Configuration cvode{
        {1e-6, Eigen::VectorXd::Constant(assembled.system().continuous_state_size(), 1e-8)}};

    const auto plain = integrate(cvode, false);
    advance(*plain, 1e-3);
    Expect(!plain->timings().wheel_rail_contact,
           name + ": an integration that is not asked times no contact");

    const auto zhai = integrate(integrators::ZhaiConfiguration{1e-4}, true);
    zhai->Synchronize();
    const auto made = zhai->timings().wheel_rail_contact;
    Expect(made && made->trial_context_wheel_rail_contact_wall_seconds == 0.0 &&
               !made->parallel_jacobian,
           name + ": making and synchronizing an integration is not timed");
    advance(*zhai, 2e-4);
    const double advanced =
        zhai->timings().wheel_rail_contact->trial_context_wheel_rail_contact_wall_seconds;
    zhai->Synchronize();
    Expect(advanced > 0.0 && advanced <= zhai->timings().advance_wall_seconds &&
               zhai->timings().wheel_rail_contact->trial_context_wheel_rail_contact_wall_seconds ==
                   advanced,
           name + ": the contact of an advance is timed, and synchronizing adds nothing to it");

    const auto timed = integrate(cvode, true);
    advance(*timed, 1e-3);
    const auto& timings = timed->timings();
    const double trial = timings.wheel_rail_contact->trial_context_wheel_rail_contact_wall_seconds;
    const auto& columns = timings.wheel_rail_contact->parallel_jacobian;
    const int workers = timed->ledger()
                            .total_statistics()
                            .requested_dense_finite_difference_jacobian_worker_count;
    Expect(columns && trial > 0.0 && columns->wheel_rail_contact_worker_seconds > 0.0 &&
               columns->wheel_rail_contact_worker_seconds <= columns->columns_worker_seconds &&
               columns->columns_worker_seconds <= workers * columns->columns_wall_seconds &&
               trial + columns->columns_wall_seconds <= timings.advance_wall_seconds,
           name + ": the parallel Jacobian's columns and the contact within them are timed");

    // Told to fail calls for fewer wheels than all, the solver fails the first evaluation of
    // an advance where it takes its wheels one by one, and otherwise the Jacobian's columns,
    // which ask it for the wheels they have moved.
    const auto failing = integrate(cvode, true);
    solver.fails_below_wheel_count =
        static_cast<std::size_t>(assembled.wheel_rail_contact_force_plan()->interface_count());
    bool failed = false;
    try {
        advance(*failing, 1e-3);
    } catch (const std::exception&) {
        failed = true;
    }
    solver.fails_below_wheel_count = 0;
    const auto& spent = *failing->timings().wheel_rail_contact;
    const auto& among = *spent.parallel_jacobian;
    Expect(failed &&
               (solver.TakesAllWheelsAtOnce() ? among.wheel_rail_contact_worker_seconds
                                              : spent.trial_context_wheel_rail_contact_wall_seconds) >=
                   kFailingSeconds &&
               among.wheel_rail_contact_worker_seconds <= among.columns_worker_seconds &&
               among.columns_worker_seconds <= workers * among.columns_wall_seconds &&
               spent.trial_context_wheel_rail_contact_wall_seconds + among.columns_wall_seconds <=
                   failing->timings().advance_wall_seconds,
           name + ": an evaluation that fails counts for the time it took");
}

// When the solver uses a distinct method for finite differences, the derivative batch
// uses it for both sides of each difference in CVODE's Jacobian and reuses the baseline
// loads for unchanged wheels, regardless of the thread count. With springs
// that bear more in the workspaces for differences, the run stays within kPairedAgreement of
// the plain one, which a difference with one end from each method does not, and two threads
// match the full team. Baselines are timed separately. A solver that takes all wheels at
// once for its loads may take them one by one for differences: its calls there have one
// wheel each, and the run ends where it did.
void CheckPairedDifferences(const cfg::AssembledVehicleSystem& assembled,
                            orvd::system_assembly::SystemRuntimeContext& context,
                            SpringSolver& solver, const std::string& name) {
    namespace integrators = orvd::integrators;
    using orvd::vehicle_simulation::VehicleIntegration;
    const auto& system = assembled.system();
    const int state_size = system.continuous_state_size();
    const auto wheels =
        static_cast<std::uint64_t>(assembled.wheel_rail_contact_force_plan()->interface_count());
    const int threads = omp_get_max_threads();

    // Every run starts where the context stands now.
    const double start = context.time_seconds();
    Eigen::VectorXd initial(state_size);
    system.CopyContinuousState(context, initial);
    const auto current_hints = context.wheel_rail_projection_station_hints_meters();
    const std::vector<double> hints(current_hints.begin(), current_hints.end());

    struct Run {
        bool failed{false};
        Eigen::VectorXd end;
        std::uint64_t jacobians{};
        std::uint64_t jacobian_evaluations{};
        int workers{};
        int contact_workers{};
        std::uint64_t finite_difference_solves{};
        std::size_t largest_finite_difference_call{};
        std::size_t largest_load_call{};
        orvd::vehicle_simulation::IntegrationTimings timings;
    };
    const integrators::ContinuousStateErrorTolerances tolerances{
        1e-6, Eigen::VectorXd::Constant(state_size, 1e-8)};
    const integrators::CvodeBdf2Configuration cvode{tolerances};
    const auto run = [&](int with_threads,
                         integrators::SystemIntegrationMethodConfiguration method) {
        system.SetTimeContinuousStateAndWheelRailProjectionHints(context, start, initial, hints);
        omp_set_num_threads(with_threads);
        solver.finite_difference_solves = 0;
        solver.largest_finite_difference_call = 0;
        solver.largest_load_call = 0;
        integrators::SystemIntegrationConfiguration configuration{std::move(method)};
        configuration.times_wheel_rail_contact = true;
        VehicleIntegration integration(std::move(configuration), assembled, context, start + 1.0,
                                       [](const orvd::vehicle_simulation::IntegrationFailure&) {});
        Run result;
        const std::array<double, 2> times{start, start + kPairedRunSeconds};
        try {
            result.end = integration.Advance(times[1], times).col(1);
        } catch (const std::exception&) {
            result.failed = true;
        }
        const auto& statistics = integration.ledger().total_statistics();
        result.jacobians = statistics.jacobian_evaluation_count;
        result.jacobian_evaluations = statistics.linear_solver_right_hand_side_evaluation_count;
        result.workers = statistics.peak_jacobian_worker_count;
        result.contact_workers = statistics.peak_contact_worker_count;
        result.finite_difference_solves =
            static_cast<std::uint64_t>(solver.finite_difference_solves);
        result.largest_finite_difference_call = solver.largest_finite_difference_call;
        result.largest_load_call = solver.largest_load_call;
        result.timings = integration.timings();
        return result;
    };
    const auto same = [](const Eigen::VectorXd& a, const Eigen::VectorXd& b) {
        return (a.array() == b.array()).all();
    };
    const auto columns = static_cast<std::uint64_t>(state_size);

    const auto check_seed = [&] {
        const auto& plan = assembled.compiled_plan();
        auto column = system.CreateFiniteDifferenceRuntimeContext(start);
        system.CopyContextLocalData(context, *column);
        Eigen::VectorXd current(state_size);
        system.CopyContinuousState(context, current);
        plan.SetStateWithHistory(*column, context.time_seconds(), current, context);
        (void)plan.CalcJointReactions(context);
        const int before = solver.calls;
        plan.SeedEvaluationCachesFrom(context, *column);
        (void)plan.CalcJointReactions(*column);
        Expect((solver.calls == before) == !solver.distinct_finite_differences,
               name + ": identical inputs reuse the base loads only with the same method");
    };
    check_seed();
    const Run plain = run(threads, cvode);
    Expect(!plain.failed && plain.jacobians > 0 &&
               plain.jacobian_evaluations == plain.jacobians * columns &&
               plain.finite_difference_solves == 0 &&
               !plain.timings.wheel_rail_contact->parallel_jacobian->baseline,
           name + ": with one method the columns are differenced from the integrator's derivative");

    solver.distinct_finite_differences = true;
    solver.finite_difference_support_newtons = kFiniteDifferenceSupport;
    check_seed();
    // One worker sees both points. At each, only the two wheels of the
    // perturbed wheelset should need solving, even after the other point.
    const auto& model = assembled.model();
    Eigen::MatrixXd points = initial.replicate(1, 2);
    for (int column = 0; column < 2; ++column) {
        const auto& carrier = assembled.wheel_rail_contact_force_plan()->carrier_definition(column);
        const auto wheelset = model.GetRigidBodyByName(carrier.body_name);
        points(model.num_generalized_positions() +
                   model.GetFreeBodyVelocityRange(wheelset).start(),
               column) += 0.01;
    }
    using integrators::internal::SystemDerivativeBatch;
    const auto worker = [&] {
        auto trial = system.CreateFiniteDifferenceRuntimeContext(start);
        auto rhs = std::make_unique<integrators::SystemRhsBridge>(
            system, assembled.compiled_plan(), *trial, integrators::NoCallTimeAppliedForces{});
        return SystemDerivativeBatch::Worker{std::move(trial), std::move(rhs)};
    };
    std::vector<SystemDerivativeBatch::Worker> workers;
    workers.push_back(worker());
    SystemDerivativeBatch batch(
        system, assembled.compiled_plan(), context, std::move(workers), worker());
    Eigen::MatrixXd derivatives(state_size, points.cols());
    solver.finite_difference_solves = 0;
    const auto result = batch.Evaluate(start, initial, points, derivatives);
    Expect(!result.baseline_failure && result.failures.size() == 2 &&
               !result.failures[0] && !result.failures[1] &&
               solver.finite_difference_solves == static_cast<int>(wheels) + 4,
           name + ": each point must reuse the baseline loads on every unchanged wheel");

    const Run more = run(threads, cvode);
    Expect(!more.failed && more.jacobians > 0 &&
               more.jacobian_evaluations == more.jacobians * (columns + 1) &&
               more.finite_difference_solves >= more.jacobians * wheels &&
               (more.end - plain.end).cwiseAbs().maxCoeff() <= kPairedAgreement,
           name + ": springs that bear more at both ends of a difference leave the run in place");
    const auto& spent = *more.timings.wheel_rail_contact;
    const auto& baseline = spent.parallel_jacobian->baseline;
    Expect(baseline && baseline->wheel_rail_contact_wall_seconds > 0.0 &&
               baseline->wheel_rail_contact_wall_seconds <= baseline->wall_seconds &&
               spent.trial_context_wheel_rail_contact_wall_seconds + baseline->wall_seconds +
                       spent.parallel_jacobian->columns_wall_seconds <=
                   more.timings.advance_wall_seconds,
           name + ": the baselines and the contact within them are timed apart from the columns");

    const Run two = run(2, cvode);
    Expect(!two.failed && two.workers == 2 && two.jacobians > 0 &&
               two.jacobian_evaluations == two.jacobians * (columns + 1) &&
               same(two.end, more.end),
           name + ": two threads match the full team, to the last bit");

    if (solver.TakesAllWheelsAtOnce()) {
        solver.finite_differences_one_by_one = true;
        const Run apart = run(threads, cvode);
        solver.finite_differences_one_by_one = false;
        const int separate = std::min(threads, static_cast<int>(wheels));
        Expect(more.contact_workers == 1 && apart.contact_workers == separate &&
                   !apart.failed && apart.largest_load_call == wheels &&
                   apart.finite_difference_solves > 0 &&
                   apart.largest_finite_difference_call == 1 && same(apart.end, more.end),
               name + ": differences taken wheel by wheel beside loads taken all at once end "
                      "where the run did");
    }

    // Both methods now give the same loads, so only the call count distinguishes them.
    solver.finite_difference_support_newtons = 0.0;
    const integrators::Radau5Configuration radau5{tolerances};
    const Run serial = run(1, radau5);
    const Run parallel = run(threads, radau5);
    Expect(serial.finite_difference_solves == 0 && parallel.finite_difference_solves == 0,
           name + ": Radau5 must use the ordinary contact method for every column");
    const auto bytes = static_cast<std::size_t>(state_size) * sizeof(double);
    Expect(!serial.failed && !parallel.failed && serial.workers == 1 && parallel.workers > 1 &&
               std::memcmp(serial.end.data(), parallel.end.data(), bytes) == 0,
           name + ": serial and parallel Radau5 must reach bitwise identical endpoints");

    const auto newmark = integrators::test::NewmarkSettings(
        kPairedRunSeconds, system.internal_state_range().size());
    const Run one = run(1, newmark);
    const Run many = run(threads, newmark);
    Expect(one.finite_difference_solves == 0 && many.finite_difference_solves == 0,
           name + ": Newmark must use the ordinary contact method for every column");
    Expect(!one.failed && !many.failed && one.workers == 1 && many.workers > 1 &&
               std::memcmp(one.end.data(), many.end.data(), bytes) == 0,
           name + ": serial and parallel Newmark must reach bitwise identical endpoints");

    solver.distinct_finite_differences = false;
    omp_set_num_threads(threads);
    system.SetTimeContinuousStateAndWheelRailProjectionHints(context, start, initial, hints);
}

// The contact forces of GZ18 on the spring solver: as it starts to run, and after its second
// wheelset alone has been pushed. The table of the observed replay goes into `tables`.
std::array<ContactForces, 2> RunOnSprings(const std::filesystem::path& root,
                                          const std::filesystem::path& tables, bool all_at_once) {
    const std::string name = all_at_once ? "all wheels at once" : "wheel by wheel";
    const auto solver = std::make_shared<SpringSolver>(all_at_once);
    auto stated = LibraryVehicle(root, "gz18");
    stated.contact->solver = solver;

    const auto start = orvd::equilibrium::SolveRunningStart(stated, kSpeed);
    Expect(solver->calls > 0 && solver->radii > 0,
           name + ": the start asks the solver for loads and radii");
    for (const auto& carrier : stated.blocks.front().contact->carriers)
        ExpectNear(
            std::abs(OnTrack(start, carrier.body_name)
                         .body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second
                         .y()),
            kSpeed / kRollingRadius, 1e-9, name + ": " + carrier.body_name + " turns at the radius");

    const int calls_of_the_start = solver->calls;
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    auto& context = *scene.initial_context;
    Expect(solver->calls > calls_of_the_start, name + ": the run asks the solver");
    ExpectWheelLoads(assembled, context, start, name);

    const auto count = static_cast<std::size_t>(plan->interface_count());
    const auto workspace = plan->CreateWorkspace();
    const auto observe = [&] {
        ContactForces seen{std::vector<orvd::multibody_model::AppliedBodyWrench>(count),
                           std::vector<orvd::forces::WheelRailContactInterfaceObservation>(count)};
        plan->CalcAppliedForcesAndObservations(
            system.GetMultibodyComponentView(context, system.multibody_component()).context(),
            *workspace, context.wheel_rail_projection_station_hints_meters(),
            context.nominal_rail_offsets_meters(), seen.wrenches, seen.wheels);
        return seen;
    };
    std::array<ContactForces, 2> seen;
    int calls_before = solver->calls;
    seen[0] = observe();
    if (all_at_once) {
        const bool one_call =
            solver->calls == calls_before + 1 && solver->powers.size() == count;
        Expect(one_call, name + ": one call takes every wheel");
        // In plan order.
        const auto multibody = system.GetMultibodyComponentView(context, system.multibody_component());
        for (std::size_t i = 0; one_call && i < count; ++i) {
            const auto& wrench = seen[0].wrenches[i];
            const auto velocity = model.CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                multibody.context(), wrench.body);
            ExpectNear(
                wrench.force_newtons.dot(
                    velocity.translational_velocity_at_frame_origin_meters_per_second()) +
                    wrench.torque_about_point_newton_metres.dot(
                        velocity.angular_velocity_radians_per_second()),
                solver->powers[i], 1e-6,
                name + ": the power of the load on " +
                    std::string(plan->interface_name(static_cast<int>(i))));
        }
    }

    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(context, state);
    const auto second_wheelset = model.GetRigidBodyByName(plan->carrier_definition(1).body_name);
    state[system.generalized_velocities_state_range().start() +
          model.GetFreeBodyVelocityRange(second_wheelset).start()] += 0.01;
    system.SetContinuousState(context, state);
    calls_before = solver->calls;
    seen[1] = observe();
    if (all_at_once)
        Expect(solver->calls == calls_before + 1 && solver->powers.size() == 2,
               name + ": one call takes only the two wheels that moved");

    // Observed in the context itself, the contact is solved once: the forces that the joint
    // reactions need in the same state are found there.
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> wheels(count);
    calls_before = solver->calls;
    system.CalcWheelRailContactObservations(context, wheels);
    const int calls_of_the_observation = solver->calls;
    (void)assembled.compiled_plan().CalcJointReactions(context);
    Expect(calls_of_the_observation > calls_before && solver->calls == calls_of_the_observation,
           name + ": the joint reactions after an observation in the context ask the solver nothing");

    // Asked for what the solver tells beyond the loads. The calls it takes to solve so many
    // wheels: one for them all, or one for each.
    const auto calls_for = [&](int solved_wheels) { return all_at_once ? 1 : solved_wheels; };
    std::vector<orvd::forces::WheelRailContactSolverObservation> told(count);
    const auto ask = [&](bool with_detail) {
        for (auto& one : told) one.solver.detail_wanted = with_detail;
        const int before = solver->calls;
        system.CalcWheelRailContactObservations(context, wheels, told);
        return solver->calls - before;
    };
    // Every interface has what the solver told of its own wheel, and its patch's moment.
    const auto each_has_its_own = [&] {
        for (std::size_t i = 0; i < count; ++i) {
            const auto& patch = wheels[i].patches[0];
            const auto& values = told[i].solver.patch_values;
            if (!(wheels[i].contact_patch_count == 1 && values.size() == 6 &&
                  values[0] == patch.contact_point_in_carrier_track_frame_meters.y() &&
                  values[1] == patch.force_on_wheel_in_carrier_track_frame_newtons.x() &&
                  values[2] == patch.force_on_wheel_in_carrier_track_frame_newtons.y() &&
                  Same(told[i].patch_moment_on_wheel_in_carrier_track_frame_newton_meters[0],
                       Vector3d(values[3], values[4], values[5]))))
                return false;
        }
        return true;
    };
    const auto details = [&] {
        std::vector<const contact::WheelContactDetail*> kept;
        for (const auto& one : told) kept.push_back(one.solver.detail.get());
        return kept;
    };
    const auto none = std::vector<const contact::WheelContactDetail*>(count, nullptr);
    const auto push = [&](int carrier) {
        const auto wheelset = model.GetRigidBodyByName(plan->carrier_definition(carrier).body_name);
        state[system.generalized_velocities_state_range().start() +
              model.GetFreeBodyVelocityRange(wheelset).start()] += 0.01;
        system.SetContinuousState(context, state);
    };

    // The loads in the context were not observed: every wheel is solved again, once.
    Expect(ask(false) == calls_for(static_cast<int>(count)) && each_has_its_own() && details() == none,
           name + ": an observation of loads solved without one solves every wheel again");
    Expect(ask(false) == 0 && each_has_its_own(), name + ": and is then held by the context");
    // Their detail was not kept: solved once more, and held with it.
    Expect(ask(true) == calls_for(static_cast<int>(count)) && each_has_its_own(),
           name + ": a detail not kept is solved for");
    const auto kept = details();
    Expect(std::ranges::none_of(kept, [](const auto* detail) { return detail == nullptr; }),
           name + ": every wheel has its detail");
    calls_before = solver->calls;
    (void)assembled.compiled_plan().CalcJointReactions(context);
    Expect(ask(true) == 0 && solver->calls == calls_before && details() == kept,
           name + ": the joint reactions and a second asking find the same solution");
    Expect(ask(false) == 0 && details() == none,
           name + ": a detail held is not handed over where none is wanted");

    // Only the wheels of the wheelset that moved are solved, and are told of themselves.
    push(2);
    Expect(ask(false) == calls_for(2) && each_has_its_own(),
           name + ": only the two wheels that moved are solved and observed");
    // Loads solved without an observation replace the ones observed before.
    push(3);
    (void)assembled.compiled_plan().CalcJointReactions(context);
    Expect(ask(false) == calls_for(2) && each_has_its_own(),
           name + ": loads replaced by the run are solved again to be observed");

    // A replay of four samples of one state, with the detail of the second and the last
    // wanted: the first sample is solved, the second once more for its detail, and the
    // rest is found. The solver's columns go into a table beside the patch table.
    const orvd::vehicle_simulation::PassiveContactObservationPlan replay(
        assembled, scene.body_placements, {});
    const cfg::SimulationSampleClock clock(3'000'000, 1'000'000);
    const auto times = clock.MakeSampleTimesSeconds();
    const Eigen::MatrixXd states = state.replicate(1, static_cast<Eigen::Index>(times.size()));
    const std::array<std::size_t, 2> wanted{1, 3};
    std::vector<std::array<std::size_t, 2>> taken;
    const orvd::vehicle_simulation::ContactDetailRequest request{
        wanted, [&](const orvd::vehicle_simulation::VehicleContactSample& sample,
                    std::size_t interface, const contact::WheelContactDetail&) {
            taken.push_back({static_cast<std::size_t>(sample.sample_index), interface});
        }};
    calls_before = solver->calls;
    const auto samples = replay.Replay(
        context, clock, times, states,
        [&](const auto&, orvd::system_assembly::SystemRuntimeContext& replayed) {
            (void)assembled.compiled_plan().CalcJointReactions(replayed);
        },
        {}, &request);
    Expect(solver->calls - calls_before == 2 * calls_for(static_cast<int>(count)),
           name + ": a replay solves a state once, and once more for a detail it lacks");
    std::vector<std::array<std::size_t, 2>> expected_taken;
    for (std::size_t sample : wanted)
        for (std::size_t i = 0; i < count; ++i) expected_taken.push_back({sample, i});
    Expect(taken == expected_taken,
           name + ": the details of the wanted samples are handed over, interface by interface");
    std::filesystem::create_directory(tables);
    samples.WriteTables(tables);
    std::ifstream table(tables / "contact_solver_patches.tsv");
    std::string header, row;
    std::getline(table, header);
    std::size_t rows = 0;
    while (std::getline(table, row)) ++rows;
    Expect(samples.solver_patch_columns().size() == 6 && rows == times.size() * count &&
               header.ends_with("\ttwist_moment_x_newton_metres\ttwist_moment_y_newton_metres"
                                "\ttwist_moment_z_newton_metres"),
           name + ": the solver's columns are written row for row beside the patch table");
    CheckContactTimings(assembled, context, *solver, name);
    CheckPairedDifferences(assembled, context, *solver, name);
    return seen;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::printf("usage: verify_exchanged_contact_solver <repository root> <fixture directory>\n");
        return 2;
    }
    const std::filesystem::path root(argv[1]);
    // The tables go into a directory that this run makes and removes.
    std::filesystem::create_directories(argv[2]);
    const auto tables =
        std::filesystem::path(argv[2]) /
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    if (!std::filesystem::create_directory(tables)) {
        std::printf("the fixture directory %s is taken\n", tables.string().c_str());
        return 1;
    }
    const auto wheel_by_wheel = RunOnSprings(root, tables / "wheel_by_wheel", false);
    const auto all_at_once = RunOnSprings(root, tables / "all_at_once", true);
    std::filesystem::remove_all(tables);
    Expect(Same(wheel_by_wheel[0], all_at_once[0]),
           "wheel by wheel and all at once give the same forces at the start");
    Expect(Same(wheel_by_wheel[1], all_at_once[1]),
           "and the same after the second wheelset has been pushed");
    Expect(!Same(wheel_by_wheel[0], wheel_by_wheel[1]), "the push changes the forces");
    if (failure_count == 0) std::printf("the exchanged contact solver: all checks passed\n");
    return failure_count == 0 ? 0 : 1;
}
