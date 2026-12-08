#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_vtt_straight_line_controller.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace {
namespace cfg = orvd::configuration;
namespace ctl = orvd::control;
namespace vp = orvd::vehicle_project;
namespace sim = orvd::vehicle_simulation;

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

void CheckChannelOrder(const cfg::AssembledVehicleSystem& assembly,
                       orvd::system_assembly::SystemRuntimeContext& accepted,
                       const cfg::VttStraightLineBinding& binding) {
    ctl::VttControlCommand marks;
    for (std::size_t i = 0; i < marks.angles_radians.size(); ++i)
        marks.angles_radians[i] = .001 * static_cast<double>(i + 1);
    for (std::size_t i = 0; i < marks.torques_newton_metres.size(); ++i)
        marks.torques_newton_metres[i] = static_cast<double>(i + 1);

    const cfg::internal::VttControlChannelOrder order(assembly, binding.angle_channels, binding.torque_channels);
    const auto sorted = order.InSystemOrder(marks);
    assembly.system().SetHeldInputs(accepted, {sorted.angles_radians, sorted.torques_newton_metres});
    const auto& held = accepted.held_inputs();
    const auto names = assembly.model().angle_parameter_names();
    const auto& plan = *assembly.active_torque_plan();
    for (std::size_t i = 0; i < names.size(); ++i) {
        const auto expected = std::ranges::find(binding.angle_channels, names[i]) - binding.angle_channels.begin();
        Require(held.angles_radians[static_cast<Eigen::Index>(i)] ==
                marks.angles_radians.at(static_cast<std::size_t>(expected)), "angle reached the wrong channel");
    }
    for (int i = 0; i < plan.channel_count(); ++i) {
        const auto expected = std::ranges::find(binding.torque_channels, plan.channel_name(i)) -
                              binding.torque_channels.begin();
        Require(held.torques_newton_metres[i] == marks.torques_newton_metres.at(static_cast<std::size_t>(expected)),
                "torque reached the wrong channel");
    }
    Require(sorted.angles_radians != marks.angles_radians &&
            sorted.torques_newton_metres != marks.torques_newton_metres, "fixture must permute both groups");
}

void Run(const std::filesystem::path& data, const std::filesystem::path& parameters) {
    const auto document = vp::ReadProjectDocument(data / "vehicle_library/vtt/subsystem.json", data);
    auto input = vp::ResolveProjectAssemblyInput(document.model, 9.81, {}, {});
    auto& model = input.blocks.front().mechanics;
    std::ranges::reverse(model.angle_driven_frames);
    std::ranges::reverse(model.active_torque_couples);
    const auto assembled = cfg::AssembleMechanicalSystem(input);
    const auto& assembly = *assembled.vehicle_system;
    auto& accepted = *assembled.initial_context;
    const auto asset = cfg::LoadVttStraightLineControllerFromJsonFile(parameters);
    const ctl::VttStraightLineController controller(asset.gains);
    auto probe = assembly.system().CreateDefaultRuntimeContext(0.0);
    CheckChannelOrder(assembly, *probe, asset.binding);

    auto missing = asset.binding;
    missing.observation_frame = "absent_frame";
    ExpectRefusal([&] { cfg::VttStraightLineEventSession invalid(assembly, missing, controller); },
                  "$.binding.observation_frame: no frame named 'absent_frame'");
    missing = asset.binding;
    missing.angle_channels[2] = "absent_angle";
    ExpectRefusal([&] { cfg::VttStraightLineEventSession invalid(assembly, missing, controller); },
                  "$.binding.angle_channels[2]: no unbound channel named 'absent_angle'");
    missing = asset.binding;
    missing.torque_channels.back() = "absent_torque";
    ExpectRefusal([&] { cfg::VttStraightLineEventSession invalid(assembly, missing, controller); },
                  "$.binding.torque_channels[11]: no unbound channel named 'absent_torque'");

    cfg::VttStraightLineEventSession session(assembly, asset.binding, controller);
    constexpr cfg::VttReferenceLine line{.offset_meters = .05, .heading_radians = 0};
    constexpr double target = 6.1;
    ctl::VttStraightLineControllerState reference_memory{};
    const auto& held = accepted.held_inputs();
    Require(held.angles_radians.isZero(0) && held.torques_newton_metres.isZero(0), "startup inputs differ");

    const cfg::internal::VttControlChannelOrder order(assembly, asset.binding.angle_channels, asset.binding.torque_channels);
    auto check_event = [&](std::uint64_t k) {
        const auto event = session.ApplyUpdate(accepted, line, target);
        Require(event.ordinal == k && event.time_seconds == static_cast<double>(k) * ctl::kVttControlPeriodSeconds,
                "event ordinal or accepted time differs");
        const auto& obs = event.observation;
        const auto expected = controller.Step(obs.forward_speed_meters_per_second, obs.lateral_error_meters,
                                               obs.heading_error_radians, target, reference_memory);
        Require(event.command.angles_radians == expected.command.angles_radians &&
                event.command.torques_newton_metres == expected.command.torques_newton_metres,
                "event must commit exactly one recurrence");
        reference_memory = expected.next_state;
        const auto ordered = order.InSystemOrder(event.command);
        Require(std::ranges::equal(ordered.angles_radians, held.angles_radians) &&
                std::ranges::equal(ordered.torques_newton_metres, held.torques_newton_metres),
                "both groups of held inputs must change together");
    };
    check_event(0);

    const cfg::IntegrationParameters ode{cfg::OdeIntegrationParameters{
        cfg::OdeIntegrationMethod::kCvodeBdf5, 1e-7, 1e-8, 1e-8, 1e-6, 1e-3},
        orvd::integrators::kDefaultMaximumInternalStepsPerAdvance};
    auto numerics = sim::MakeVehicleIntegrationConfiguration(ode, assembly.system());
    // Commit U0 once even if the initial backend construction has to be retried.
    auto exhausted = numerics;
    exhausted.maximum_internal_steps_per_advance = 0;
    ExpectRefusal([&] { sim::VehicleIntegration fails(exhausted, assembly, accepted, 1, [](const auto&) {}); },
                  "maximum_internal_steps_per_advance");
    ExpectRefusal([&] { (void)session.ApplyUpdate(accepted, line, target); }, "awaiting backend synchronization");
    sim::VehicleIntegration integration(std::move(numerics), assembly, accepted, 1, [](const auto&) {});
    session.ConfirmBackendSynchronized();

    for (std::uint64_t k = 1; k <= 100; ++k) {
        session.RequireReadyToAdvance();
        const std::array times{accepted.time_seconds(), session.next_event_time_seconds()};
        integration.Advance(times.back(), times);
        if (k == 100) break;
        if (k == 1) {
            const auto before = held;
            const auto next_time = session.next_event_time_seconds();
            ExpectRefusal([&] { (void)session.ApplyUpdate(accepted,
                {.offset_meters = std::numeric_limits<double>::quiet_NaN()}, target); }, "a frame angle is not finite");
            Require(before.angles_radians == held.angles_radians &&
                    before.torques_newton_metres == held.torques_newton_metres &&
                    next_time == session.next_event_time_seconds(), "refused update partially committed");
            ExpectRefusal([&] { session.RequireReadyToAdvance(); }, "committed control event");
        }
        check_event(k);
        auto synchronize = [&](auto sync_backend) {
            sync_backend();
            session.ConfirmBackendSynchronized();
        };
        if (k == 1) {
            // Inject an error at the synchronization boundary of an already committed event.
            const auto before = held;
            const double next = session.next_event_time_seconds();
            ExpectRefusal([&] { synchronize([] { throw std::runtime_error("injected sync failure"); }); },
                          "injected sync failure");
            ExpectRefusal([&] { session.RequireReadyToAdvance(); }, "synchronized backend");
            ExpectRefusal([&] { (void)session.ApplyUpdate(accepted, line, target); },
                          "awaiting backend synchronization");
            Require(accepted.time_seconds() == times.back() && next == session.next_event_time_seconds() &&
                    before.angles_radians == held.angles_radians &&
                    before.torques_newton_metres == held.torques_newton_metres,
                    "failed synchronization changed the committed event");
        }
        synchronize([&] { integration.Synchronize(); });
    }
    const auto terminal = session.Observe(accepted, line);
    Require(accepted.time_seconds() == 1 && session.next_event_time_seconds() == 1 &&
            std::isfinite(terminal.forward_speed_meters_per_second), "terminal observation must not submit U100");
}
}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 3) throw std::invalid_argument("expected data root and controller parameters");
        Run(argv[1], argv[2]);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
