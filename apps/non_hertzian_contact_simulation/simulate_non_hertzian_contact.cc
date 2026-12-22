// Runs a rail vehicle project on CONTACT-rs instead of the default wheel-rail contact solver.
//
// The project gives the vehicle, its stated state, the track with its irregularity, and the
// simulation settings. The vehicle starts to run at the speed given here: in its stated
// state, the rail under every wheel is shifted for the wheel's target load, and every axle is
// set turning. The result directory is that of a project's run, with the CONTACT-rs settings
// beside it.

#include <algorithm>
#include <charconv>
#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

#include <Eigen/Core>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/contact_rs/contact_rs_solver.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/project_irregularity.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "orvd/vehicle_simulation/simulation_failure_archive.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "project_run_records.h"

namespace {
namespace fs = std::filesystem;
namespace cfg = orvd::configuration;
namespace project = orvd::vehicle_project;
namespace sim = orvd::vehicle_simulation;

constexpr auto kProgressPeriod = std::chrono::seconds(10);

double Speed(std::string_view text) {
    double speed{};
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), speed);
    if (error != std::errc{} || end != text.data() + text.size())
        throw std::invalid_argument("the speed is no number: " + std::string(text));
    return speed;
}

void Run(const fs::path& project_file, const fs::path& data_root, const fs::path& settings_file,
         double speed_meters_per_second, const fs::path& output) {
    sim::RequireFailureResultDestinationAvailable(output);
    sim::SimulationResultDirectory result(output);
    // The run reads the copy the result keeps.
    const auto settings_copy = result.working_path() / "contact_rs_settings.json";
    fs::copy_file(settings_file, settings_copy);

    const project::VehicleProjectFileLocation location{project_file.parent_path(),
                                                       project_file.stem().stem().string()};
    if (project::VehicleProjectFilePath(location) != project_file)
        throw std::invalid_argument("expected a <name>.vehicle_project.json file");
    const auto stated = project::ReadVehicleProjectFile(location, data_root);
    if (!stated.track)
        throw std::invalid_argument("the project has no track");
    auto input = project::ResolveProjectAssemblyInput(
        {project::ProjectModel(stated),
         project::ProjectRun(stated, project::RequireProjectGravity(stated)),
         {}},
        project::ResolveProjectIrregularity(stated.track->irregularity, data_root,
                                            location.directory));
    // The settings of the contact alone make none: a wheel has to be declared on the rail.
    if (!input.contact ||
        std::ranges::none_of(input.blocks, [](const cfg::MechanicalAssemblyBlock& block) {
            return block.contact.has_value();
        }))
        throw std::invalid_argument("the project has no wheel-rail contact");
    // From here on the solver stays with the input: the start and the run share it.
    input.contact->solver = orvd::contact_rs::MakeContactRsSolver(
        orvd::contact_rs::ReadContactRsSettings(settings_copy), *input.contact,
        input.track->cross_section);
    std::cerr << "starting at " << speed_meters_per_second << " m/s\n";
    const auto start = orvd::equilibrium::SolveRunningStart(input, speed_meters_per_second);
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    auto& context = *scene.initial_context;

    const auto& settings = stated.simulation;
    const cfg::SimulationSampleClock clock(settings.duration_nanoseconds,
                                           settings.sample_period_nanoseconds);
    const auto times = clock.MakeSampleTimesSeconds();
    Eigen::VectorXd initial(assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(context, initial);
    auto inputs = orvd::simulate_project::ProjectRunInputs(stated, start, project_file, data_root);
    inputs.wheel_rail->wheel_rail_contact_strategy_identifier = "contact_rs";
    inputs.contact_point_origin =
        "carrier-projection Track-T origin; reference point of the patch's force and moment";
    inputs.nominal_rail_offsets_meters = sim::NominalRailOffsetsByInterface(assembled, context);

    sim::VehicleIntegration integration(
        sim::MakeVehicleIntegrationConfiguration(settings.integration, assembled.system()),
        assembled, context, clock.terminal_time_seconds(),
        [&](const sim::IntegrationFailure& failure) {
            if (const auto record =
                    sim::RecordPassiveSimulationFailure(output, inputs, assembled, initial, failure))
                std::cerr << "failure recorded in " << record->string() << '\n';
        });
    auto next_report = std::chrono::steady_clock::now();
    auto states = integration.Advance(clock.terminal_time_seconds(), times, [&](double accepted) {
        if (const auto now = std::chrono::steady_clock::now(); now >= next_report) {
            std::cerr << "advanced to " << accepted << " s of " << clock.terminal_time_seconds()
                      << " s\n";
            next_report = now + kProgressPeriod;
        }
    });
    std::cerr << "observing " << times.size() << " samples\n";
    const auto observations =
        orvd::simulate_project::ProjectContactObservations(assembled, scene.body_placements, start);
    sim::PublishPassiveSimulationResult(result, assembled, clock, times, states, integration,
                                        context, &observations, inputs);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 6) {
        std::cerr << "usage: orvd_simulate_non_hertzian_contact PROJECT DATA_ROOT "
                     "CONTACT_RS_SETTINGS SPEED_METERS_PER_SECOND OUTPUT_DIR\n";
        return 2;
    }
    try {
        Run(fs::absolute(argv[1]), fs::absolute(argv[2]), fs::absolute(argv[3]), Speed(argv[4]),
            fs::absolute(argv[5]));
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
