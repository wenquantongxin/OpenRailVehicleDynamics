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
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "orvd/scene_record/scene_record_writer.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "orvd/vehicle_simulation/playback_scene_sampling.h"
#include "orvd/vehicle_simulation/simulation_failure_archive.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "project_scene_assets.h"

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
    const configuration::MechanicalAssemblyInput& assembly, const ProjectRunPaths& paths) {
    const auto& vehicle = project.vehicle_definition;
    vehicle_simulation::PassiveSimulationInputs inputs{
        paths.project, paths.data_root, vehicle.vehicle_name,
        vehicle.mechanical_definition_identifier,
        project.initial_state.load_condition_identifier,
        *project.gravitational_acceleration_meters_per_second_squared, project.simulation,
        std::nullopt, std::nullopt};
    if (project.track) {
        auto& track = inputs.track.emplace();
        for (const auto& block : assembly.blocks) {
            for (const auto& state : block.free_bodies) {
                if (const auto* body = std::get_if<configuration::FreeBodyStartupState>(&state))
                    track.longitudinal_velocities_meters_per_second.emplace(
                        configuration::SolverObjectName(body->body_name),
                        body->body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second.x());
            }
        }
        const auto& source = project.track->irregularity;
        if (const auto* library = std::get_if<vehicle_project::LibraryIrregularity>(&source))
            track.external_irregularity = library->identifier;
        else if (const auto* imported = std::get_if<vehicle_project::ImportedIrregularity>(&source))
            track.external_irregularity = paths.project.parent_path() / imported->manifest_path;
    }
    if (const auto& contact = assembly.contact)
        inputs.wheel_rail.emplace(contact->wheel.profile.identifier(), contact->rail_profile_identifier,
                                  contact->computation.contact_strategy_identifier);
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
            } else if constexpr (std::is_same_v<Subject, vehicle_project_editing::InstanceSubject>) {
                output << "subsystem '" << subject.path << "'";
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

vehicle_simulation::PassiveContactObservationPlan ProjectContactObservations(
    const vehicle_project::AssembledVehicleProject& project) {
    const auto& assembled = project.vehicle_system();
    const auto& contact = *assembled.contact_force_plan();
    std::unordered_set<std::string_view> carrier_bodies;
    for (int carrier = 0; carrier < contact.carrier_count(); ++carrier)
        carrier_bodies.insert(contact.carrier_definition(carrier).body_name);
    std::vector<std::string> track_bodies, world_bodies;
    for (const auto& placement : project.body_placements()) {
        if (!carrier_bodies.contains(placement.body_name))
            track_bodies.push_back(placement.body_name);
    }
    for (const auto& block : project.assembly_input().blocks) {
        if (block.uses_track_coordinates)
            continue;
        for (const auto& body : block.mechanics.rigid_bodies)
            world_bodies.push_back(configuration::SolverObjectName(body.name));
    }
    return {assembled, project.body_placements(), track_bodies, world_bodies};
}

void WriteProjectScene(
    const fs::path& directory, const vehicle_project_editing::VehicleProjectEditingSession& session,
    const configuration::AssembledVehicleSystem& assembled, scene_observation::SceneTopology topology,
    const vehicle_simulation::PlaybackSamplingTimes& samples, const Eigen::MatrixXd& states,
    bool dense_intermediate_samples) {
    const auto& project = session.project();
    const vehicle_simulation::PlaybackSceneSampler sampler(assembled.model(), topology, dense_intermediate_samples);
    scene_record::SceneRecordWriter writer(
        directory, {.topology = std::move(topology), .scalar_definitions = {},
                    .nominal_sample_period_seconds =
                        static_cast<double>(project.simulation.frame_period_nanoseconds) * 1e-9},
        simulate_project::MakeProjectSceneAssets(project), sampler.has_wheel_spin_angles());
    simulate_project::ProjectSceneTrack track(*session.preview());
    std::vector<multibody_model::RigidBodyHandle> track_bodies;
    for (const auto& body : session.checked_assembly()->body_placements())
        track_bodies.push_back(assembled.model().GetRigidBodyByName(body.body_name));
    const auto& system = assembled.system();
    auto context = system.CreateDefaultRuntimeContext(0.0);
    std::size_t frame_index = 0;
    for (std::size_t column = 0; column < samples.times_seconds.size(); ++column) {
        const auto& frame = samples.frames[frame_index];
        const bool record_frame = column == frame.column;
        if (!record_frame && !project.track)
            continue;
        const double time = samples.times_seconds[column];
        system.SetTimeAndContinuousState(*context, time, states.col(column));
        const auto component = system.GetMultibodyComponentView(*context, system.multibody_component());
        track.IncludeBodyOrigins(assembled.model(), component.context(), track_bodies);
        if (record_frame) {
            writer.WriteFrame(sampler.Sample(component.context(), frame_index, samples.frames.size(),
                                             time, frame.time_nanoseconds));
            ++frame_index;
        }
    }
    track.WriteTo(writer);
    writer.Close();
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
        vehicle_project::ReadVehicleProjectFile(location, paths.data_root), location, paths.data_root);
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
    const auto samples = vehicle_simulation::MakePlaybackSamplingTimes(
        clock, settings.frame_period_nanoseconds);
    Eigen::VectorXd initial(assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(*context, initial);
    const auto inputs = ProjectRunInputs(session.project(), snapshot->assembly_input(), paths);
    const auto record_failure = [&](const vehicle_simulation::IntegrationFailure& failure) {
        failure_record = vehicle_simulation::RecordPassiveSimulationFailure(
            paths.output, inputs, assembled, initial, failure);
    };
    WriteProgress({{"phase", "advance"}, {"accepted_time_seconds", context->time_seconds()},
                   {"terminal_time_seconds", clock.terminal_time_seconds()}});
    vehicle_simulation::VehicleIntegration integration(
        vehicle_simulation::MakeVehicleIntegrationConfiguration(settings.integration,
                                                                assembled.system()),
        assembled, *context, clock.terminal_time_seconds(), record_failure);
    // Always report the first and final internal endpoints. Limit intervening pipe writes
    // by wall time so a small integration step does not flood the reader.
    auto next_update = std::chrono::steady_clock::time_point::min();
    const auto report_step = [&](double accepted_time_seconds) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= next_update || accepted_time_seconds == clock.terminal_time_seconds()) {
            WriteProgress({{"phase", "advance"}, {"accepted_time_seconds", accepted_time_seconds}});
            next_update = now + std::chrono::milliseconds(250);
        }
    };
    auto sampled_states = integration.Advance(clock.terminal_time_seconds(), samples.times_seconds, report_step);
    WriteProgress({{"phase", "observation"}, {"accepted_time_seconds", context->time_seconds()},
                   {"sample_count", clock.sample_count()}});
    std::optional<vehicle_simulation::PassiveContactObservationPlan> observation_plan;
    if (assembled.contact_force_plan())
        observation_plan.emplace(ProjectContactObservations(*snapshot));
    WriteProjectScene(result.working_path() / "scene_record", session, assembled,
                      observation_plan ? observation_plan->scene_topology()
                                       : scene_observation::DescribeSceneTopology(assembled.model(), nullptr),
                      samples, sampled_states, integration.ledger().integration_required());
    // Both clocks are ordered, so table columns can be compacted in place after recording.
    if (samples.output_columns.size() != samples.times_seconds.size()) {
        for (std::size_t index = 0; index < samples.output_columns.size(); ++index)
            sampled_states.col(index) = sampled_states.col(samples.output_columns[index]);
        sampled_states.conservativeResize(Eigen::NoChange, samples.output_columns.size());
    }
    const auto times = clock.MakeSampleTimesSeconds();
    std::optional<vehicle_simulation::PassiveContactSamples> contact;
    if (observation_plan)
        contact.emplace(observation_plan->Replay(*context, clock, times, sampled_states));
    WriteProgress({{"phase", "publication"}, {"accepted_time_seconds", context->time_seconds()}});
    vehicle_simulation::PublishPassiveSimulationResult(
        result, assembled, clock, times, sampled_states, integration,
        contact ? &*contact : nullptr, inputs);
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
