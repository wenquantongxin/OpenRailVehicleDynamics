#include "orvd/vehicle_simulation/passive_simulation_archive.h"

#include <fstream>
#include <iomanip>
#include <limits>
#include <nlohmann/json.hpp>

#include "integration_statistics_json.h"
#include "integration_timing.h"
#include "orvd/scene_observation/body_state.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "passive_simulation_metadata.h"
#include "simulation_result_error.h"

namespace orvd::vehicle_simulation {
namespace {
using Json = nlohmann::json;

std::ofstream OpenResult(const std::filesystem::path& path) {
    std::ofstream output(path);
    if (!output)
        RejectSimulationResult("could not open '" + path.string() + "'");
    return output;
}

void WriteJsonResult(const std::filesystem::path& path, const Json& document) {
    auto output = OpenResult(path);
    output << document.dump(2) << '\n';
    CloseResultStream(output, path);
}

Json BoundaryCrossing(const TrackBoundaryUse& crossing) {
    if (!crossing.observed)
        return nullptr;
    return {{"carrier_name", crossing.carrier_name},
            {"sample_index", crossing.sample_index},
            {"track_station_meters", crossing.track_station_meters},
            {"definition_boundary_meters", crossing.definition_boundary_meters}};
}

Json WriteWorldBodyObservations(const std::filesystem::path& path,
                                const configuration::AssembledVehicleSystem& assembled,
                                const configuration::SimulationSampleClock& clock,
                                std::span<const double> sample_times,
                                const Eigen::Ref<const Eigen::MatrixXd>& states) {
    const scene_observation::BodyStateSampler sampler(assembled.model());
    auto context = assembled.system().CreateDefaultRuntimeContext(0.0);
    auto output = OpenResult(path);
    output << std::setprecision(std::numeric_limits<double>::max_digits10)
           << "sample_index\ttime_nanoseconds\ttime_seconds";
    for (const auto& name : sampler.names()) {
        for (const auto* column :
             {"position_x_meters", "position_y_meters", "position_z_meters", "orientation_w",
              "orientation_x", "orientation_y", "orientation_z",
              "linear_velocity_x_meters_per_second", "linear_velocity_y_meters_per_second",
              "linear_velocity_z_meters_per_second", "angular_velocity_x_radians_per_second",
              "angular_velocity_y_radians_per_second", "angular_velocity_z_radians_per_second"})
            output << '\t' << name << '.' << column;
    }
    output << '\n';
    for (std::size_t sample = 0; sample < sample_times.size(); ++sample) {
        assembled.system().SetTimeAndContinuousState(*context, sample_times[sample],
                                                     states.col(static_cast<Eigen::Index>(sample)));
        const auto component = assembled.system().GetMultibodyComponentView(
            *context, assembled.system().multibody_component());
        output << sample << '\t' << clock.TargetTimeNanoseconds(sample) << '\t'
               << sample_times[sample];
        for (const auto& body : sampler.Sample(component.context())) {
            for (double value : body.position_meters)
                output << '\t' << value;
            for (double value : body.orientation_wxyz)
                output << '\t' << value;
            for (double value : body.linear_velocity_meters_per_second)
                output << '\t' << value;
            for (double value : body.angular_velocity_radians_per_second)
                output << '\t' << value;
        }
        output << '\n';
    }
    CloseResultStream(output, path);
    return {{"file", "observations.tsv"},
            {"row_join_key", {"sample_index", "time_nanoseconds"}},
            {"body_names", sampler.names()},
            {"reference_frame", "world"},
            {"orientation", "world_from_body_wxyz"}};
}

}  // namespace

void PublishPassiveSimulationResult(
    SimulationResultDirectory& directory, const configuration::AssembledVehicleSystem& assembled,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& sampled_states, const VehicleIntegration& integration,
    const PassiveContactSamples* contact_samples, const PassiveSimulationInputs& inputs) {
    const auto& working = directory.working_path();
    Json metadata = PassiveRunMetadata(inputs, assembled, sampled_states.col(0));
    const int positions = assembled.model().num_generalized_positions();
    const int velocities = assembled.model().num_generalized_velocities();
    const int series = assembled.force_plan().series_spring_damper_force_state_count();
    const auto* contact = assembled.contact_force_plan();
    metadata["assembled_state_and_force_layout"] = {
        {"generalized_position_count", positions},
        {"generalized_velocity_count", velocities},
        {"series_force_state_count", series},
        {"vehicle_body_wrench_count", assembled.force_plan().body_wrench_count()},
        {"contact_body_wrench_count", contact ? contact->body_wrench_count() : 0}};
    metadata["continuous_state_observation_contract"] =
        ContinuousStateObservationContract(clock);
    metadata["completed"] = true;
    metadata["sample_count"] = clock.sample_count();
    double observation_seconds = 0.0;
    double write_seconds = 0.0;
    if (contact_samples) {
        metadata["physical_observation_contract"] =
            ContactObservationColumns(*contact);
        const auto convention = DescribeContactPatchConvention();
        metadata["contact_observation_contract"] = {
            {"interface_totals_frame", convention.interface_totals_frame},
            {"contact_point_origin", convention.contact_point_origin},
            {"local_tangential_forces", convention.local_tangential_forces},
            {"primary_patch_rule", convention.primary_patch_rule},
            {"maximum_returned_patch_count", convention.maximum_returned_patch_count}};
        const auto& line = contact->track_geometry();
        metadata["base_track_definition_interval_meters"] = {line.start_track_station_meters(),
                                                             line.end_track_station_meters()};
        metadata["boundary_use"] = {{"before_definition_interval",
                                     BoundaryCrossing(contact_samples->before_definition_interval)},
                                    {"after_definition_interval",
                                     BoundaryCrossing(contact_samples->after_definition_interval)}};
        metadata["longest_zero_contact_run_samples"] = contact_samples->longest_zero_contact_runs;
        observation_seconds = contact_samples->observation_wall_seconds;
        ScopedIntegrationTimer timer(write_seconds);
        contact_samples->WriteTables(working);
    } else {
        ScopedIntegrationTimer timer(observation_seconds);
        metadata["physical_observation_contract"] = WriteWorldBodyObservations(
            working / "observations.tsv", assembled, clock, sample_times, sampled_states);
    }
    {
        ScopedIntegrationTimer timer(write_seconds);
        WriteContinuousStates(working / "continuous_states.tsv", clock, sample_times,
                              sampled_states, positions, velocities, series);
        WriteJsonResult(working / "metadata.json", metadata);
    }
    Json performance{{"integration_work", IntegrationWorkToJson(integration.ledger())},
                     {"numerical_timings", IntegrationTimingsToJson(integration.timings())}};
    performance["integrator_recipe_identifier"] = integration.method_identifier();
    performance["advance_wall_seconds"] = integration.timings().advance_wall_seconds;
    performance["observation_wall_seconds"] = observation_seconds;
    performance["data_and_metadata_write_wall_seconds"] = write_seconds;
    WriteJsonResult(working / "performance.json", performance);
    const auto marker = working / "COMPLETE";
    auto complete = OpenResult(marker);
    complete << clock.sample_count() << " samples\n";
    CloseResultStream(complete, marker);
    directory.Publish();
}

}  // namespace orvd::vehicle_simulation
