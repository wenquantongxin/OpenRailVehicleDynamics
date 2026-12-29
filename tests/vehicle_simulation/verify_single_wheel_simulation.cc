#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "orvd/vehicle_simulation/simulation_result_curves.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "tyre_test_system.h"

namespace {
using namespace orvd;
namespace vs = vehicle_simulation;

void Near(double actual, double expected, const char* what) {
    const double tolerance = 1e-8 * (std::abs(expected) < 1e-8 ? 1.0 : std::abs(expected));
    if (!(std::abs(actual - expected) <= tolerance)) {
        throw std::runtime_error(std::string(what) + ": measured " + std::to_string(actual) +
                                 ", expected " + std::to_string(expected));
    }
}

void CheckInitialAcceleration() {
    auto input = vs::test::MakeTyreTestInput();
    auto& block = input.blocks.front();
    block.revolute_joints.front().angular_rate_radians_per_second = -10;
    const auto run = configuration::AssembleMechanicalSystem(input);
    const auto& assembly = *run.vehicle_system;
    const auto& model = assembly.model();
    Eigen::VectorXd derivative(assembly.system().continuous_state_size());
    assembly.compiled_plan().CalcStateTimeDerivatives(*run.initial_context, derivative);
    const int v = assembly.system().generalized_velocities_state_range().start();
    const auto acceleration = [&](const char* joint) {
        return derivative[v + model.GetJointVelocityRange(model.GetJointByName(joint)).start()];
    };
    // The carriage and wheel translate together; only the wheel spins. World +Z points down.
    const auto& tyre = block.mechanics.tyre_road_contacts.front();
    const double fx = tyre_road_contact::CalcFe253Steady(tyre.parameters, 1, 1, 1000, 3, 10 * 0.375 - 3, 0)
                          .longitudinal_force_newtons;
    Near(acceleration("travel"), fx / 5, "longitudinal acceleration");
    Near(acceleration("spin"), 0.375 * fx / 2, "wheel angular acceleration");
}

void CheckTyreDiagnostics() {
    auto input = vs::test::MakeTyreTestInput();
    auto& block = input.blocks.front();
    block.mechanics.tyre_road_contacts.front().name = "axle.left";
    block.tyre_lateral_forces.clear();
    try {
        (void)configuration::AssembleMechanicalSystem(input);
        throw std::runtime_error("missing tyre initial force was accepted");
    } catch (const std::invalid_argument& error) {
        if (std::string_view(error.what()).find("axle.left") == std::string_view::npos) throw;
    }
    block.tyre_lateral_forces.push_back({"axle.left", 100.0});
    auto invalid = input;
    invalid.blocks.front().mechanics.tyre_road_contacts.front().parameters.relaxation_length_meters = 0.0;
    try {
        (void)configuration::AssembleMechanicalSystem(invalid);
        throw std::runtime_error("zero relaxation length was accepted at assembly");
    } catch (const std::invalid_argument& error) {
        const std::string_view message(error.what());
        if (!message.contains("axle.left") || !message.contains("relaxation_length_meters")) throw;
    }
    block.prismatic_joints.front().linear_rate_meters_per_second = 0;
    const auto run = configuration::AssembleMechanicalSystem(input);
    auto& system = *run.vehicle_system;
    Eigen::VectorXd derivative(system.system().continuous_state_size());
    try {
        system.compiled_plan().CalcStateTimeDerivatives(*run.initial_context, derivative);
        throw std::runtime_error("zero longitudinal speed was accepted");
    } catch (const std::invalid_argument& error) {
        const std::string_view message(error.what());
        if (message.find("axle.left") == message.npos || message.find("0 m/s") == message.npos) throw;
    }
}

void CheckWheelResult(const std::filesystem::path& path) {
    const auto input = vs::test::MakeTyreTestInput();
    const auto run = configuration::AssembleMechanicalSystem(input);
    auto& context = *run.initial_context;
    const auto& assembly = *run.vehicle_system;
    const configuration::SimulationSettings settings{200'000'000, 10'000'000, 10'000'000, 1,
        {configuration::OdeIntegrationParameters{
             configuration::OdeIntegrationMethod::kCvodeBdf5, 1e-12, 1e-13, 1e-13, 1e-10, 1e-11}, 10000}};
    const configuration::SimulationSampleClock clock(settings.duration_nanoseconds, settings.sample_period_nanoseconds);
    const auto times = clock.MakeSampleTimesSeconds();
    vs::VehicleIntegration integration(vs::MakeVehicleIntegrationConfiguration(settings.integration, assembly.system()),
        assembly, context, times.back(), [](const vs::IntegrationFailure&) {});
    constexpr std::size_t turn = 10;
    const auto first_inputs = context.held_inputs();
    const std::span<const double> sample_times(times);
    Eigen::MatrixXd states(assembly.system().continuous_state_size(), times.size());
    states.leftCols(turn + 1) = integration.Advance(times[turn], sample_times.first(turn + 1));
    // Observe the event endpoint before changing the input, then sample the next interval.
    const std::array new_angle{0.1};
    assembly.system().SetHeldInputs(context, {.angles_radians = new_angle});
    integration.Synchronize();
    const auto next = integration.Advance(times.back(), sample_times.subspan(turn));
    states.rightCols(next.cols() - 1) = next.rightCols(next.cols() - 1);
    vs::SimulationResultDirectory directory(path);
    vs::PublishPassiveSimulationResult(directory, assembly, clock, times, states, integration, context, nullptr,
        {.project_file = {}, .data_root = {}, .vehicle_name = "single wheel", .mechanical_definition_identifier = {},
         .load_condition_identifier = {}, .gravitational_acceleration_meters_per_second_squared = input.gravitational_acceleration_meters_per_second_squared,
         .settings = settings, .track = {}, .wheel_rail = {}},
        [&](std::size_t sample) -> const auto& { return sample <= turn ? first_inputs : context.held_inputs(); });

    vs::SimulationResultCurves result(path);
    const auto& state = result.channels("continuous_states.tsv");
    const auto fy = std::ranges::find(state, "lateral_force_newtons", &vs::ResultCurveChannel::quantity);
    if (fy == state.end() || fy->object != "tyre" || fy->unit != "N" || fy->reference_frame != "tyre_forward_left_up")
        throw std::runtime_error("missing leftward tyre state in published results");
    const std::array selected{static_cast<std::size_t>(fy - state.begin())};
    constexpr auto reactions = "joint_reactions.tsv";
    const auto& components = result.channels(reactions);
    const auto ry = std::ranges::find_if(components, [](const auto& channel) {
        return channel.object == "spin" && channel.quantity == "force_y_newtons";
    });
    if (ry == components.end() || ry->reference_frame != "world" || ry->unit != "N")
        throw std::runtime_error("missing world Y reaction on the wheel");
    const std::array reaction_y{static_cast<std::size_t>(ry - components.begin())};
    constexpr auto table = "tyre_observations.tsv";
    const auto& channels = result.channels(table);
    if (channels.size() != 6 || !std::ranges::all_of(channels, [](const auto& channel) {
            return channel.object == "tyre" && channel.reference_frame == "tyre_forward_left_up";
        })) throw std::runtime_error("expected six observations in tyre coordinates");
    constexpr std::array<std::size_t, 6> all{0, 1, 2, 3, 4, 5};
    for (std::size_t i = 0; i < times.size(); ++i) {
        const auto stamp = clock.TargetTimeNanoseconds(i);
        const auto values = result.ReadSample(table, all, stamp).values;
        const double lateral_force = *result.ReadSample("continuous_states.tsv", selected, stamp).values.at(0);
        if (i <= turn) {
            Near(lateral_force,
                 100 * std::exp(-4 * times[i]), "relaxed leftward force");
            Near(*values.at(0), 1000, "normal force");
            Near(*values.at(1), 0, "pure rolling longitudinal force");
            Near(*values.at(2), 0, "pure rolling slip");
            Near(*values.at(5), 8, "absolute spin along leftward axis");
        }
        const double angle = i <= turn ? 0 : new_angle.front();
        // The wheel has zero world Y acceleration, so its joint balances the tyre's world Y force.
        Near(*result.ReadSample(reactions, reaction_y, stamp).values.at(0),
             lateral_force * std::cos(angle) - *values.at(1) * std::sin(angle), "wheel joint force at output time");
        Near(*values.at(3), -std::tan(angle), "sideslip tangent at output time");
        Near(*values.at(4), angle, "travel angle at output time");
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        CheckInitialAcceleration();
        CheckTyreDiagnostics();
        const auto path = std::filesystem::path(argv[1]) /
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
        std::filesystem::create_directories(path.parent_path());
        CheckWheelResult(path);
        std::filesystem::remove_all(path);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
