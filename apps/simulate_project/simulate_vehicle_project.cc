#include <chrono>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "orvd/vehicle_simulation/simulation_failure_archive.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace {
namespace fs = std::filesystem;
using namespace orvd;

struct ProjectRunPaths {
    fs::path project, data_root, output;
};

std::optional<ProjectRunPaths> ParsePaths(int argc, char** argv) {
    if (argc != 6)
        return std::nullopt;
    ProjectRunPaths paths{fs::absolute(argv[1]), {}, {}};
    for (int argument = 2; argument < 6; argument += 2) {
        const std::string_view option(argv[argument]);
        if (option == "--data-root" && paths.data_root.empty())
            paths.data_root = fs::absolute(argv[argument + 1]);
        else if (option == "--output" && paths.output.empty())
            paths.output = fs::absolute(argv[argument + 1]);
        else
            return std::nullopt;
    }
    return paths;
}

vehicle_simulation::PassiveSimulationInputs ProjectRunInputs(
    const vehicle_project::VehicleProject& project,
    const configuration::AssembledVehicleContactScenario* scenario, const ProjectRunPaths& paths) {
    const auto& vehicle = project.vehicle_definition;
    vehicle_simulation::PassiveSimulationInputs inputs{
        paths.project, paths.data_root, vehicle.vehicle_name,
        vehicle.mechanical_definition_identifier,
        project.initial_state.load_condition_identifier,
        *project.gravitational_acceleration_meters_per_second_squared, project.simulation,
        std::nullopt, std::nullopt};
    if (project.track) {
        auto& track = inputs.track.emplace(vehicle_simulation::PassiveTrackInputs{
            project.track->vehicle_layout_reference_track_station_meters, {}, {}});
        for (const auto& body : project.initial_state.free_bodies)
            track.longitudinal_velocities_meters_per_second.emplace(
                body.body_name,
                body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second
                    .x());
        const auto& source = project.track->irregularity;
        if (const auto* library = std::get_if<vehicle_project::LibraryIrregularity>(&source))
            track.irregularity = library->identifier;
        else if (const auto* imported = std::get_if<vehicle_project::ImportedIrregularity>(&source))
            track.irregularity = paths.project.parent_path() / imported->manifest_path;
        else if (std::holds_alternative<vehicle_project::ProjectSpectrum>(source))
            track.irregularity =
                vehicle_simulation::ProjectSpectrumLocation{"$.track.irregularity.spectrum"};
    }
    if (scenario)
        inputs.wheel_rail = scenario->initial_context().wheel_rail_binding();
    return inputs;
}

std::string CheckDiagnostic(const vehicle_project_editing::MechanicalCheckMessage& message) {
    std::ostringstream output;
    if (message.subject) {
        std::visit([&output](const auto& subject) {
            using Subject = std::decay_t<decltype(subject)>;
            if constexpr (std::is_same_v<Subject, vehicle_project::ElementReference>) {
                output << vehicle_project::ElementKindWord(subject.kind) << " '" << subject.name << "'";
            } else if constexpr (std::is_same_v<Subject, vehicle_project_editing::ProjectSettings>) {
                output << vehicle_project_editing::ProjectSettingsWord(subject);
            } else {
                output << subject.group << '.' << subject.table;
                if (subject.index)
                    output << '[' << *subject.index << ']';
            }
        }, *message.subject);
    }
    if (message.property_name)
        output << (message.subject ? "." : "") << *message.property_name;
    if (message.subject || message.property_name)
        output << ": ";
    output << message.reason;
    return output.str();
}

// Stdout carries one immediately readable JSON event per line. Diagnostics go to stderr.
void WriteProgress(const nlohmann::json& event) {
    std::cout << event << std::endl;
}

void WriteFailure(const std::string& reason, const std::optional<fs::path>& record) {
    const nlohmann::json location = record ? nlohmann::json(record->string()) : nlohmann::json(nullptr);
    WriteProgress({{"phase", "failed"}, {"reason", reason}, {"failure_record", location}});
}

std::vector<std::string> NonCarrierFreeBodyNames(
    const configuration::AssembledVehicleSystem& assembled) {
    const auto& contact = *assembled.contact_force_plan();
    std::unordered_set<std::string_view> carrier_bodies;
    for (int carrier = 0; carrier < contact.carrier_count(); ++carrier)
        carrier_bodies.insert(contact.carrier_definition(carrier).body_name);
    std::vector<std::string> bodies;
    for (const auto& instance : assembled.instance_bindings()) {
        for (const auto& body : instance.binding.free_body_names) {
            if (!carrier_bodies.contains(body))
                bodies.push_back(body);
        }
    }
    return bodies;
}

int SimulateProject(const ProjectRunPaths& paths, std::optional<fs::path>& failure_record) {
    vehicle_simulation::RequireFailureResultDestinationAvailable(paths.output);
    vehicle_simulation::SimulationResultDirectory result(paths.output);
    const vehicle_project::VehicleProjectFileLocation location{
        paths.project.parent_path(), paths.project.stem().stem().string()};
    if (vehicle_project::VehicleProjectFilePath(location) != paths.project)
        throw std::invalid_argument("expected a <name>.vehicle_project.json file");
    const auto failure_path = vehicle_simulation::FailureResultPath(paths.output);
    WriteProgress({{"phase", "check"},
                   {"working_directories", {result.working_path(),
                       vehicle_simulation::FailureResultWorkingDirectory(failure_path)}}});
    vehicle_project_editing::VehicleProjectEditingSession session(
        vehicle_project::ReadVehicleProjectFile(location), location, paths.data_root);
    const auto check = session.CheckMechanics();
    for (const auto& warning : check.warnings) {
        std::cerr << "Warning: " << CheckDiagnostic(warning) << '\n';
    }
    if (!check.refusals.empty()) {
        std::string reason;
        for (const auto& refusal : check.refusals) {
            if (!reason.empty()) reason += '\n';
            reason += CheckDiagnostic(refusal);
        }
        std::cerr << reason << '\n';
        WriteFailure(reason, std::nullopt);
        return 1;
    }
    const auto snapshot = session.checked_assembly();
    auto context = snapshot->CreateRunContext();
    const auto& assembled = snapshot->vehicle_system();
    const auto& settings = session.project().simulation;
    const configuration::SimulationSampleClock clock(settings.duration_nanoseconds,
                                                     settings.sample_period_nanoseconds);
    const auto times = clock.MakeSampleTimesSeconds();
    Eigen::VectorXd initial(assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(*context, initial);
    const auto* scenario = snapshot->contact_scenario();
    const auto inputs = ProjectRunInputs(session.project(), scenario, paths);
    // The backend reports its own failures before rethrowing. The outer phase also
    // covers endpoint verification, observation and publication.
    bool failure_attempted = false;
    const auto record_failure = [&](const vehicle_simulation::IntegrationFailure& failure) {
        if (failure_attempted)
            return;
        failure_attempted = true;
        failure_record = vehicle_simulation::RecordPassiveSimulationFailure(
            paths.output, inputs, assembled, initial, failure);
    };
    const char* phase = "advance";
    WriteProgress({{"phase", phase}, {"accepted_time_seconds", context->time_seconds()},
                   {"terminal_time_seconds", clock.terminal_time_seconds()}});
    vehicle_simulation::VehicleIntegration integration(
        vehicle_simulation::MakeVehicleIntegrationConfiguration(settings.integration,
                                                                assembled.system()),
        assembled, *context, clock.terminal_time_seconds(),
        configuration::IntegrationMethodWord(settings.integration.method), record_failure);
    try {
        // Always report the first and final internal endpoints. Limit intervening pipe writes
        // by wall time so a small integration step does not flood the reader.
        auto next_update = std::chrono::steady_clock::time_point::min();
        const auto report_step = [&](double accepted_time_seconds) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_update || accepted_time_seconds == clock.terminal_time_seconds()) {
                WriteProgress({{"phase", phase}, {"accepted_time_seconds", accepted_time_seconds}});
                next_update = now + std::chrono::milliseconds(250);
            }
        };
        const auto trajectory = integration.AdvancePassiveWindow(times, initial, report_step);
        phase = "observation";
        WriteProgress({{"phase", phase}, {"accepted_time_seconds", context->time_seconds()},
                       {"sample_count", times.size()}});
        std::optional<vehicle_simulation::PassiveContactSamples> contact;
        if (scenario) {
            const vehicle_simulation::PassiveContactObservationPlan plan(
                *scenario, NonCarrierFreeBodyNames(assembled));
            contact.emplace(plan.Replay(*context, clock, times, trajectory.sampled_states));
        }
        phase = "publication";
        WriteProgress({{"phase", phase}, {"accepted_time_seconds", context->time_seconds()}});
        vehicle_simulation::PublishPassiveSimulationResult(
            result, assembled, clock, times, trajectory.sampled_states, integration,
            contact ? &*contact : nullptr, inputs);
    } catch (...) {
        record_failure({phase, clock.terminal_time_seconds(), clock.terminal_time_seconds(),
                        context->time_seconds(), std::current_exception(), integration.ledger(),
                        integration.timings()});
        throw;
    }
    WriteProgress({{"phase", "complete"}, {"accepted_time_seconds", context->time_seconds()},
                   {"sample_count", times.size()}, {"output_directory", paths.output.string()}});
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    std::optional<fs::path> failure_record;
    try {
        const auto paths = ParsePaths(argc, argv);
        if (!paths) {
            const std::string usage =
                "usage: orvd_simulate_project PROJECT --data-root ROOT --output DIR";
            std::cerr << usage << '\n';
            WriteFailure(usage, std::nullopt);
            return 2;
        }
        return SimulateProject(*paths, failure_record);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        WriteFailure(error.what(), failure_record);
        return 1;
    }
}
