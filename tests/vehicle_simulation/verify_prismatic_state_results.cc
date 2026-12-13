#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>

#include <nlohmann/json.hpp>

#include "basic_coordinate_advancer_contract.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "orvd/vehicle_simulation/simulation_result_curves.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "passive_simulation_metadata.h"

namespace {

using namespace orvd::integrators::internal;
using namespace orvd::integrators::internal::test;
using namespace orvd::vehicle_simulation;

void VerifyPrismaticStateResults(const std::filesystem::path& directory) {
    SimpleSystem slider;
    const Eigen::Vector2d initial{0.3, -0.2};
    const orvd::configuration::SimulationSampleClock clock(300'000'000, 100'000'000);
    const auto times = clock.MakeSampleTimesSeconds();
    orvd::configuration::NewmarkIntegrationParameters parameters{clock.sample_period_nanoseconds(), {}};
    parameters.newton.translation = {1e-12, 2e-12, 3e-12, 4.0};
    parameters.newton.angle.position_correction = 0.0;
    const auto configuration = MakeVehicleIntegrationConfiguration({parameters, 3}, *slider.system);
    const auto& method = std::get<orvd::integrators::NewmarkConfiguration>(configuration.method);
    Require(method.nonlinear_solver.translation && !method.nonlinear_solver.angle &&
                !method.nonlinear_solver.quaternion,
            "only translation scales should reach the prismatic system");
    NewmarkContinuousStateAdvancer advancer(*slider.problem, 0.0, initial, method);
    const auto& expanded = advancer.expanded_configuration().nonlinear_solver;
    const auto& translation = parameters.newton.translation;
    Require(expanded.position_correction_scales[0] == translation.position_correction &&
                expanded.velocity_correction_scales[0] == translation.velocity_correction &&
                expanded.acceleration_residual_scales[0] == translation.acceleration_residual &&
                expanded.unknown_reference_scales[0] == translation.acceleration_reference,
            "Newmark must use all four translational scales for the slide");

    std::filesystem::create_directories(directory);
    constexpr auto table = "continuous_states.tsv";
    ContinuousStateWriter writer(directory / table, clock, times, 1, 1, 0);
    writer.Append(0, initial);
    Eigen::Vector2d endpoint;
    for (std::size_t i = 1; i < times.size(); ++i) {
        const auto step = advancer.AdvanceOneInternalStepToward(times[i], endpoint);
        Require(step.reached_stop && step.end_time_seconds == times[i], "sample must be a Newmark step endpoint");
        writer.Append(i, endpoint);
    }
    writer.Close();

    const auto layout = ContinuousStateLayout(*slider.system, initial);
    const auto& blocks = layout.at("coordinate_blocks");
    Require(blocks.size() == 1 && blocks.at(0).at("joint_kind") == "prismatic" &&
                blocks.at(0).at("family") == "translation", "wrong coordinate block for the slide");
    auto metadata = OpenSimulationResultFile(directory / "metadata.json");
    metadata << nlohmann::json{{"continuous_state_observation_contract", ContinuousStateObservationContract(clock)},
                               {"numerical_execution_contract", {{"coordinate_layout", layout}}}};
    metadata.close();

    SimulationResultCurves results(directory);
    const auto& channels = results.channels(table);
    Require(channels.size() == 2 && channels[0].column_name == "q.0" && channels[1].column_name == "v.0" &&
                channels[0].quantity == "joint_displacement" && channels[0].unit == "m" &&
                channels[1].quantity == "joint_linear_rate" && channels[1].unit == "m/s",
            "slide needs one signed displacement and one linear rate");
    for (const auto& channel : channels) {
        Require(channel.object == "slide" && channel.reference_frame == "joint_axis_in_parent_frame",
                "both slide channels must name the joint and its declared axis in the parent frame");
    }
    constexpr std::array<std::size_t, 2> selection{0, 1};
    for (std::size_t i = 0; i < times.size(); ++i) {
        const double t = times[i];
        const auto stamp = static_cast<std::int64_t>(clock.TargetTimeNanoseconds(i));
        const auto sample = results.ReadSample(table, selection, stamp);
        Require(sample.time_nanoseconds == stamp, "wrong slide sample time");
        const double displacement = initial[0] + initial[1] * t + 0.5 * t * t;
        const double speed = initial[1] + t;
        Near(sample.values.at(0).value(), displacement, 1e-8 * std::abs(displacement), "slide displacement [m]");
        Near(sample.values.at(1).value(), speed, std::max(1e-12, 1e-8 * std::abs(speed)), "slide rate [m/s]");
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        VerifyPrismaticStateResults(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
