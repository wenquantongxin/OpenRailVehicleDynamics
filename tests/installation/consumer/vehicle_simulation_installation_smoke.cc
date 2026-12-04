#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <Eigen/Core>

#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "orvd/vehicle_simulation/simulation_failure_archive.h"
#include "orvd/vehicle_simulation/simulation_result_curves.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

void ReadFreeFallWindow(const std::filesystem::path& directory) {
    using namespace orvd::vehicle_simulation;
    SimulationResultCurves curves(directory);
    if (curves.tables().size() != 2)
        throw std::runtime_error("free fall should offer the state and world-body tables");
    const auto& columns = curves.channels("observations.tsv");
    const auto found = std::ranges::find(columns, "body.position_z_meters", &ResultCurveChannel::column_name);
    if (found == columns.end() || found->object != "body" || found->unit != "m" ||
        found->reference_frame != "world")
        throw std::runtime_error("missing world height channel in the relocated result");
    const std::array selection{static_cast<std::size_t>(found - columns.begin())};
    const auto samples = curves.ReadWindow("observations.tsv", selection, 500'000'000, 501'000'000, 100);
    const auto& points = samples.at(0).segments.at(0);
    if (points.size() != 3) throw std::runtime_error("wrong sample count in the free-fall window");
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto expected_time = 500'000'000 + static_cast<std::int64_t>(i) * 500'000;
        const double seconds = static_cast<double>(expected_time) * 1e-9;
        if (points[i].time_nanoseconds != expected_time ||
            std::abs(points[i].value - (-0.5 + 0.5 * 9.81 * seconds * seconds)) > 2e-6)
            throw std::runtime_error("the installed reader returned the wrong free-fall sample");
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    try {
        const orvd::configuration::SimulationSampleClock clock(500'000'000, 500'000'000);
        Eigen::MatrixXd states(2, 2);
        states << 1.0, 1.5, 1.0, 1.0;
        orvd::vehicle_simulation::SimulationResultDirectory result(argv[1]);
        orvd::vehicle_simulation::WriteContinuousStates(
            result.working_path() / "continuous_states.tsv", clock, clock.MakeSampleTimesSeconds(),
            states, 1, 1, 0);
        result.Publish();

        std::ifstream input(result.final_path() / "continuous_states.tsv");
        std::string header;
        std::getline(input, header);
        if (header != "sample_index\ttime_nanoseconds\ttime_seconds\tq.0\tv.0")
            throw std::runtime_error("missing installed continuous-state columns");
        for (std::size_t sample = 0; sample < clock.sample_count(); ++sample) {
            std::size_t index;
            std::uint64_t nanoseconds;
            double time, position, velocity;
            if (!(input >> index >> nanoseconds >> time >> position >> velocity) ||
                index != sample || nanoseconds != clock.TargetTimeNanoseconds(sample) ||
                time != clock.TargetTimeSeconds(sample) || position != 1.0 + time || velocity != 1.0)
                throw std::runtime_error("installed simulation result lost a sample or physical state");
        }

        const auto failed_output = result.final_path().parent_path() / "failed-simulation-result";
        orvd::vehicle_simulation::RequireFailureResultDestinationAvailable(failed_output);
        const orvd::vehicle_simulation::IntegrationWorkLedger work;
        const orvd::vehicle_simulation::IntegrationTimings timings{};
        const auto cause = std::make_exception_ptr(std::runtime_error("advance failed"));
        const orvd::vehicle_simulation::SimulationFailureArchive archive{
            failed_output, "{}"};
        archive({"advance", 0.5, 0.5, 0.0, cause, work, timings});
        if (!std::filesystem::is_regular_file(orvd::vehicle_simulation::FailureResultPath(failed_output)))
            throw std::runtime_error("missing installed simulation failure record");
        ReadFreeFallWindow(argv[2]);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
