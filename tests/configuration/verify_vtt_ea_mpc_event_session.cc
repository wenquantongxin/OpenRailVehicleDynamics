#include <algorithm>
#include <array>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_vtt_ea_mpc.h"
#include "orvd/control/vtt_ea_reference_path.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace {
namespace act = orvd::actuation;
namespace cfg = orvd::configuration;
namespace ctl = orvd::control;
namespace sim = orvd::vehicle_simulation;
namespace vp = orvd::vehicle_project;

void Require(bool condition, const char* detail) {
    if (!condition) throw std::runtime_error(detail);
}

template <class Action>
void ExpectRefusal(Action action, std::string_view detail) {
    try {
        action();
    } catch (const std::exception& e) {
        if (std::string_view(e.what()).find(detail) != std::string_view::npos) return;
        throw;
    }
    throw std::runtime_error("expected refusal containing " + std::string(detail));
}

bool Equal(const ctl::VttControlCommand& a, const ctl::VttControlCommand& b) {
    return a.angles_radians == b.angles_radians && a.torques_newton_metres == b.torques_newton_metres;
}

void Run(const std::filesystem::path& data, const std::filesystem::path& parameters,
         const cfg::IntegrationMethod& method) {
    const auto document = vp::ReadProjectDocument(data / "vehicle_library/vtt/subsystem.json", data);
    auto input = vp::ResolveProjectAssemblyInput(document.model, 9.81, {}, {});
    auto& mechanics = input.blocks.front().mechanics;
    std::ranges::reverse(mechanics.angle_driven_frames);
    std::ranges::reverse(mechanics.active_torque_couples);
    std::ranges::reverse(mechanics.tyre_road_contacts);
    const auto assembled = cfg::AssembleMechanicalSystem(input);
    const auto& assembly = *assembled.vehicle_system;
    Require(assembly.force_plan().required_step_times_seconds().empty(),
            "VTT must not request time stops");
    auto& ctx = *assembled.initial_context;
    const auto& system = assembly.system();
    const auto asset = cfg::LoadVttEaMpcFromJsonFile(parameters);
    const ctl::VttEaMpcController controller(asset.controller);
    const auto& binding = asset.binding;
    // Make load capacity active so an actuator-only tick distinguishes fresh and stale wheel loads.
    auto limits = asset.actuator;
    limits.torque_capacity_per_newton = .001;
    cfg::VttEaMpcEventSession session(assembly, binding, controller, limits);

    auto missing = binding;
    missing.tyres[7] = "missing_tyre";
    ExpectRefusal([&] { cfg::VttEaMpcEventSession invalid(assembly, missing, controller, asset.actuator); },
                  "$.binding.tyres[7]");
    missing = binding;
    missing.observation_frames[2] = "missing_frame";
    ExpectRefusal([&] { cfg::VttEaMpcEventSession invalid(assembly, missing, controller, asset.actuator); },
                  "missing_frame");

    // Distinct marks make the input sign and both directions of the name binding observable.
    auto probe = system.CreateDefaultRuntimeContext(0.);
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(ctx, state);
    const auto* tyres = assembly.tyre_road_contact_force_plan();
    const auto names = assembly.model().angle_parameter_names();
    const auto* torques = assembly.active_torque_plan();
    ctl::VttControlCommand marks;
    for (std::size_t i = 0; i < marks.angles_radians.size(); ++i)
        marks.angles_radians[i] = .001 * static_cast<double>(i + 1);
    for (int i = 0; i < tyres->tyre_count(); ++i) {
        marks.torques_newton_metres[static_cast<std::size_t>(i)] = 100. + i;
        state[system.tyre_lateral_force_state_range().start() + i] = 200. + i;
    }
    system.SetContinuousState(*probe, state);
    system.SetHeldInputs(*probe, {marks.angles_radians, marks.torques_newton_metres});
    const auto sample = session.Observe(*probe);
    const auto check_held = [&](const auto& held, const ctl::VttControlCommand& command) {
        for (std::size_t i = 0; i < binding.angle_channels.size(); ++i) {
            const auto slot = std::ranges::find(names, binding.angle_channels[i]) - names.begin();
            Require(held.angles_radians[slot] == -command.angles_radians[i], "steering sign or slot differs");
        }
        for (int i = 0; i < torques->channel_count(); ++i) {
            const auto it = std::ranges::find(binding.torque_channels, torques->channel_name(i));
            const auto index = static_cast<std::size_t>(it - binding.torque_channels.begin());
            Require(held.torques_newton_metres[i] == -command.torques_newton_metres[index],
                    "torque sign or slot differs");
        }
    };
    check_held(probe->held_inputs(), sample.observation.applied);
    for (std::size_t i = 0; i < binding.tyres.size(); ++i)
        Require(sample.observation.lateral_forces_newtons[i] == 200. + tyres->tyre_index(binding.tyres[i]),
                "leftward lateral force or tyre order differs");

    const ctl::VttEaRoadTask road{-40., 130., -5.8, 2.2, 13.7, .7, .3, 30.72, -4.15, 4.3, 1.3, .3, .1};
    const ctl::VttEaReferencePath path(road, 8.8, 2.65, 5.3);
    constexpr double target_speed = 6.1;
    ctl::VttEaMpcState memory;
    ctl::VttControlCommand expected_target{}, previous{};
    unsigned decisions = 0;
    const auto update = [&](unsigned tick) {
        const auto event = session.ApplyUpdate(ctx, path, target_speed);
        Require(event.ordinal == tick && event.time_seconds == tick * act::kVttActuationPeriodSeconds,
                "commit time or ordinal differs");
        Require(event.decision == (tick % 2 == 0), "decision clock differs");
        const auto& obs = event.sample.observation;
        Require(Equal(previous, obs.applied), "feedback must contain the last actually applied inputs");
        if (event.decision) {
            auto expected = controller.Step(obs, path, target_speed, memory);
            expected_target = expected.command;
            memory = std::move(expected.next_state);
            ++decisions;
        }
        Require(Equal(event.target, expected_target), "target must advance exactly one recurrence on decision ticks");
        for (std::size_t i = 0; i < previous.angles_radians.size(); ++i)
            previous.angles_radians[i] = act::LimitVttSteering(expected_target.angles_radians[i],
                                                               previous.angles_radians[i], limits);
        for (std::size_t i = 0; i < previous.torques_newton_metres.size(); ++i)
            previous.torques_newton_metres[i] = act::LimitVttTorque(expected_target.torques_newton_metres[i],
                previous.torques_newton_metres[i], event.sample.normal_forces_newtons[i], limits).applied;
        Require(Equal(event.applied, previous), "actuator differs from current load and accepted input");
        if (tick == 1)
            Require(previous.torques_newton_metres != obs.applied.torques_newton_metres,
                    "actuator-only tick must follow the changed normal loads");
        check_held(ctx.held_inputs(), previous);
    };

    update(0);
    ExpectRefusal([&] { (void)session.ApplyUpdate(ctx, path, target_speed); }, "synchron");
    const bool coordinate = !std::holds_alternative<cfg::OdeIntegrationParameters>(method);
    const auto config = sim::MakeVehicleIntegrationConfiguration(
        {method, orvd::integrators::kDefaultMaximumInternalStepsPerAdvance}, system);
    sim::VehicleIntegration integration(config, assembly, ctx, .030, [](const auto&) {});
    Require(integration.method_identifier() == cfg::IntegrationMethodWord(method),
            "integration backend differs from the selected method");
    session.ConfirmBackendSynchronized();

    for (unsigned tick = 1; tick <= 6; ++tick) {
        session.RequireReadyToAdvance();
        const std::array times{ctx.time_seconds(), session.next_event_time_seconds()};
        if (coordinate && tick == 2) {
            // Compare the retried synchronization and an intra-step sample with a fresh,
            // endpoint-only advance from the same accepted state and actuator inputs.
            system.CopyContinuousState(ctx, state);
            system.SetTimeAndContinuousState(*probe, times.front(), state);
            system.CopyContextLocalData(ctx, *probe);
            sim::VehicleIntegration fresh(config, assembly, *probe, .030, [](const auto&) {});
            const auto reference = fresh.Advance(times.back(), times);
            const auto& work = integration.ledger().total_statistics();
            const auto before = work.successful_internal_step_count;
            const std::array dense_times{times.front(), times.front() + 12.5e-6, times.back()};
            const auto dense = integration.Advance(times.back(), dense_times);
            Require(dense.col(1).allFinite() && dense.col(2) == reference.col(1) &&
                        work.successful_internal_step_count - before ==
                            fresh.ledger().total_statistics().successful_internal_step_count,
                    "synchronization retry or dense sampling changed the accepted steps");
        } else {
            integration.Advance(times.back(), times);
        }
        if (tick == 6) break;
        if (tick == 2) {
            // Reject a non-finite candidate at the held-input write, after the controller has run.
            ExpectRefusal([&] { (void)session.ApplyUpdate(ctx, path,
                std::numeric_limits<double>::quiet_NaN()); }, "not finite");
            Require(session.next_event_time_seconds() == ctx.time_seconds(), "refusal consumed an event");
            check_held(ctx.held_inputs(), previous);
            ExpectRefusal([&] { session.RequireReadyToAdvance(); }, "committed");
        }
        update(tick);
        if (coordinate && tick == 1) {
            // Lift the free body so the real backend fails while refreshing tyre forces.
            system.CopyContinuousState(ctx, state);
            auto lifted = state;
            const auto& model = assembly.model();
            lifted[model.GetFreeBodyPositionRange(model.GetRigidBodyByName("car1")).start() + 6] -= 1.;
            system.SetContinuousState(ctx, lifted);
            ExpectRefusal([&] { integration.Synchronize(); }, "normal force must be positive");
            ExpectRefusal([&] { session.RequireReadyToAdvance(); }, "synchron");
            ExpectRefusal([&] { (void)session.ApplyUpdate(ctx, path, target_speed); }, "synchron");
            const std::array blocked{ctx.time_seconds(), session.next_event_time_seconds()};
            ExpectRefusal([&] { integration.Advance(blocked.back(), blocked); }, "synchronize");
            Require(ctx.time_seconds() == times.back(), "failed synchronization advanced time");
            check_held(ctx.held_inputs(), previous);
            system.SetContinuousState(ctx, state);
        }
        integration.Synchronize();
        session.ConfirmBackendSynchronized();
    }
    (void)session.Observe(ctx);
    Require(decisions == 3 && integration.ledger().epoch_count() == 6 &&
                ctx.time_seconds() == .030 && session.next_event_time_seconds() == ctx.time_seconds(),
            "terminal sample must not submit a command");
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 3) throw std::invalid_argument("expected data root and controller parameters");
        using Ode = cfg::OdeIntegrationMethod;
        for (const auto method : {Ode::kCvodeBdf2, Ode::kCvodeBdf5, Ode::kRadau5})
            Run(argv[1], argv[2], cfg::OdeIntegrationParameters{method, 1e-7, 1e-8, 1e-8, 1e-6, 1e-3});
        constexpr cfg::CoordinateNewtonParameters scales{1e-8, 1e-7, 1e-6, 10};
        Run(argv[1], argv[2], cfg::NewmarkIntegrationParameters{
            25'000, {12, scales, scales, scales, {}, {1e-8, 1e-8, 3e4}}});
        Run(argv[1], argv[2], cfg::ZhaiIntegrationParameters{25'000});
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
