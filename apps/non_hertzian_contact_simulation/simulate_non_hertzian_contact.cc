// Runs a rail vehicle project on CONTACT-rs instead of the default wheel-rail contact solver.
//
// The project gives the vehicle, its stated state, the track with its irregularity, and the
// simulation settings. The vehicle starts to run at the speed given here: in its stated
// state, the rail under every wheel is shifted for the wheel's target load, and every axle is
// set turning. The result directory is that of a project's run, with the CONTACT-rs settings
// beside it. Given a file that lists sample indices, it also holds the pressure and tractions
// of every loaded patch at those samples, as the tables of orvd::contact_rs::ContactRsFieldTables.
// Where the settings record calls, it holds contact_rs_problems.txt, an
// orvd::contact_rs::ContactRsRecord of the solve calls while the run advances, or of the wheels
// at the listed samples.

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/contact_rs/contact_rs_field_tables.h"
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

// The samples that the file lists, separated by white space, in ascending order.
std::vector<std::size_t> FieldSamples(const fs::path& file, std::size_t sample_count) {
    std::ifstream input(file);
    std::vector<std::size_t> samples;
    for (std::string text; input >> text;) {
        std::size_t sample{};
        const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), sample);
        if (error != std::errc{} || end != text.data() + text.size() || sample >= sample_count)
            throw std::invalid_argument("the run has " + std::to_string(sample_count) +
                                        " samples, and none is " + text);
        samples.push_back(sample);
    }
    // The list ends where the file does, or the file was not read.
    if (!input.eof())
        throw std::invalid_argument("cannot read the field samples in " + file.string());
    std::ranges::sort(samples);
    const auto repeated = std::ranges::unique(samples);
    samples.erase(repeated.begin(), repeated.end());
    return samples;
}

void Run(const fs::path& project_file, const fs::path& data_root, const fs::path& settings_file,
         double speed_meters_per_second, const fs::path& output,
         const std::optional<fs::path>& field_samples_file) {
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
    const auto& settings = stated.simulation;
    cfg::SimulationSampleClock clock(settings.duration_nanoseconds,
                                     settings.sample_period_nanoseconds);
    auto field_samples = field_samples_file
                             ? FieldSamples(*field_samples_file, clock.sample_count())
                             : std::vector<std::size_t>{};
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
    const auto solver_settings = orvd::contact_rs::ReadContactRsSettings(settings_copy);
    using orvd::contact_rs::ContactRsRecordedCalls;
    const bool records_advance =
        solver_settings.recorded_calls == ContactRsRecordedCalls::kAdvance;
    const bool records_field_samples =
        solver_settings.recorded_calls == ContactRsRecordedCalls::kFieldSamples;
    if (records_field_samples && field_samples.empty())
        throw std::invalid_argument("the settings record the field samples, and none is listed");
    std::shared_ptr<orvd::contact_rs::ContactRsRecord> record;
    if (records_advance || records_field_samples)
        record = orvd::contact_rs::MakeContactRsRecord(
            result.working_path() / "contact_rs_problems.txt", solver_settings, *input.contact,
            input.track->cross_section);
    // From here on the solver stays with the input: the start and the run share it.
    input.contact->solver = orvd::contact_rs::MakeContactRsSolver(
        solver_settings, *input.contact, input.track->cross_section, record);
    std::cerr << "starting at " << speed_meters_per_second << " m/s\n";
    const auto start = orvd::equilibrium::SolveRunningStart(input, speed_meters_per_second);
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    auto& context = *scene.initial_context;
    context.SetCoreCount(settings.core_count);

    auto times = clock.MakeSampleTimesSeconds();
    Eigen::VectorXd initial(assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(context, initial);
    auto inputs = orvd::simulate_project::ProjectRunInputs(stated, start, project_file, data_root);
    inputs.wheel_rail->wheel_rail_contact_strategy_identifier = "contact_rs";
    inputs.contact_point_origin =
        "carrier-projection Track-T origin; reference point of the patch's force and moment";
    inputs.nominal_rail_offsets_meters = sim::NominalRailOffsetsByInterface(assembled, context);

    auto integration_configuration =
        sim::MakeVehicleIntegrationConfiguration(settings.integration, assembled.system());
    // The result tells how long the advance spends in the contact.
    integration_configuration.times_wheel_rail_contact = true;
    sim::VehicleIntegration integration(
        std::move(integration_configuration), assembled, context, clock.terminal_time_seconds(),
        [&](const sim::IntegrationFailure& failure) {
            if (const auto record =
                    sim::RecordPassiveSimulationFailure(output, inputs, assembled, initial, failure))
                std::cerr << "failure recorded in " << record->string() << '\n';
        });
    auto next_report = std::chrono::steady_clock::now();
    // Recorded are the solve calls of the advance alone: not the start before it, nor the
    // replay after.
    if (records_advance)
        record->Start();
    const auto report_step = [&](double accepted) {
        if (const auto now = std::chrono::steady_clock::now(); now >= next_report) {
            std::cerr << "advanced to " << accepted << " s of " << clock.terminal_time_seconds()
                      << " s\n";
            next_report = now + kProgressPeriod;
        }
    };
    auto states = integration.AdvanceAsFarAsConstraintsAllow(clock.terminal_time_seconds(), times,
                                                             report_step);
    if (const auto& stopped = integration.stopped_by_constraints()) {
        orvd::simulate_project::ShortenRunAtConstraintStop(
            clock, inputs, static_cast<std::size_t>(states.cols()), *stopped);
        std::cerr << *stopped << '\n';
        times.resize(clock.sample_count());
        field_samples.erase(std::ranges::lower_bound(field_samples, clock.sample_count()),
                            field_samples.end());
    }
    // If no listed sample was reached, no wheel will close the record during replay.
    if (records_advance || (records_field_samples && field_samples.empty()))
        record->Finish();
    std::cerr << "observing " << times.size() << " samples\n";
    const auto observations =
        orvd::simulate_project::ProjectContactObservations(assembled, scene.body_placements, start);
    // The fields of the listed samples go into the result as the replay comes to them.
    std::optional<orvd::contact_rs::ContactRsFieldTables> field_tables;
    if (field_samples_file)
        field_tables.emplace(result.working_path());
    const auto& plan = *assembled.wheel_rail_contact_force_plan();
    const sim::ContactDetailRequest fields{
        field_samples, [&](const sim::VehicleContactSample& sample, std::size_t interface,
                           const orvd::wheel_rail_contact::WheelContactDetail& detail) {
            field_tables->Append(sample.sample_index,
                                 plan.interface_name(static_cast<int>(interface)), detail);
            if (records_field_samples) {
                record->AppendInputs(sample.sample_index, interface, detail);
                // The record closes with the last wheel of the last sample, before the
                // result is published.
                if (sample.sample_index == field_samples.back() &&
                    interface + 1 == static_cast<std::size_t>(plan.interface_count()))
                    record->Finish();
            }
        }};
    sim::PublishPassiveSimulationResult(result, assembled, clock, times, states, integration,
                                        context, &observations, inputs, {}, &fields);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 6 && argc != 7) {
        std::cerr << "usage: orvd_simulate_non_hertzian_contact PROJECT DATA_ROOT "
                     "CONTACT_RS_SETTINGS SPEED_METERS_PER_SECOND OUTPUT_DIR [FIELD_SAMPLES]\n";
        return 2;
    }
    try {
        Run(fs::absolute(argv[1]), fs::absolute(argv[2]), fs::absolute(argv[3]), Speed(argv[4]),
            fs::absolute(argv[5]),
            argc == 7 ? std::optional(fs::absolute(argv[6])) : std::nullopt);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
