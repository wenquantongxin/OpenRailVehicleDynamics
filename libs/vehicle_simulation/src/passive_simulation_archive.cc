#include "orvd/vehicle_simulation/passive_simulation_archive.h"

#include <nlohmann/json.hpp>

#include "integration_statistics_json.h"
#include "integration_timing.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "passive_simulation_metadata.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {
namespace {
using Json = nlohmann::json;

void WriteJsonResult(const std::filesystem::path& path, const Json& document) {
    auto output = OpenSimulationResultFile(path);
    output << document.dump(2) << '\n';
    output.close();
}

Json BoundaryCrossing(const TrackBoundaryUse& crossing) {
    if (!crossing.observed)
        return nullptr;
    return {{"carrier_name", crossing.carrier_name},
            {"sample_index", crossing.sample_index},
            {"track_station_meters", crossing.track_station_meters},
            {"definition_boundary_meters", crossing.definition_boundary_meters}};
}

}  // namespace

void PublishPassiveSimulationResult(
    SimulationResultDirectory& directory, const configuration::AssembledVehicleSystem& assembled,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& sampled_states, const VehicleIntegration& integration,
    const system_assembly::SystemRuntimeContext& accepted, const PassiveContactObservationPlan* contact_plan,
    const PassiveSimulationInputs& inputs, const SampleHeldInputs& held_inputs_at_sample,
    std::span<const configuration::JointReactionOutput> joint_reactions) {
    const auto& working = directory.working_path();
    Json metadata = PassiveRunMetadata(inputs, assembled, sampled_states.col(0));
    const int positions = assembled.model().num_generalized_positions();
    const int velocities = assembled.model().num_generalized_velocities();
    const int series = assembled.force_plan().series_spring_damper_force_state_count();
    const auto* contact = assembled.wheel_rail_contact_force_plan();
    metadata["assembled_state_and_force_layout"] = {
        {"generalized_position_count", positions},
        {"generalized_velocity_count", velocities},
        {"series_force_state_count", series},
        {"vehicle_body_wrench_count", assembled.force_plan().body_wrench_count()},
        {"contact_body_wrench_count", contact ? contact->body_wrench_count() : 0}};
    if (const auto* tyres = assembled.tyre_road_contact_force_plan()) {
        metadata["assembled_state_and_force_layout"]["tyre_lateral_force_state_count"] = tyres->tyre_count();
    }
    metadata["continuous_state_observation_contract"] =
        ContinuousStateObservationContract(clock);
    metadata["completed"] = true;
    metadata["sample_count"] = clock.sample_count();
    double observation_seconds = 0.0;
    double write_seconds = 0.0;
    auto mechanical = [&] {
        ScopedIntegrationTimer timer(observation_seconds);
        return WriteMechanicalObservations(working, assembled.system(), assembled.compiled_plan(), accepted,
                                           clock, sample_times, sampled_states, contact_plan,
                                           held_inputs_at_sample, joint_reactions);
    }();
    const auto& contact_samples = mechanical.wheel_rail;
    if (!contact_samples)
        metadata["physical_observation_contract"] = WorldBodyObservationContract(mechanical.world_body_names);
    if (contact_samples) {
        auto observations = ContactObservationColumns(*contact);
        if (!contact_samples->world_body_names().empty())
            observations.update(WorldBodyObservationContract(contact_samples->world_body_names()));
        metadata["physical_observation_contract"] = std::move(observations);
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
        ScopedIntegrationTimer timer(write_seconds);
        contact_samples->WriteTables(working);
    }
    {
        ScopedIntegrationTimer timer(write_seconds);
        WriteContinuousStates(working / kContinuousStatesFile, clock, sample_times,
                              sampled_states, positions, velocities, assembled.system().internal_state_range().size());
        WriteJsonResult(working / "metadata.json", metadata);
    }
    Json performance{{"integration_work", IntegrationWorkToJson(integration.ledger())},
                     {"numerical_timings", IntegrationTimingsToJson(integration.timings())}};
    performance["integrator_recipe_identifier"] = integration.method_identifier();
    performance["advance_wall_seconds"] = integration.timings().advance_wall_seconds;
    performance["observation_wall_seconds"] = observation_seconds;
    performance["data_and_metadata_write_wall_seconds"] = write_seconds;
    WriteJsonResult(working / "performance.json", performance);
    auto complete = OpenSimulationResultFile(working / "COMPLETE");
    complete << clock.sample_count() << " samples\n";
    complete.close();
    directory.Publish();
}

}  // namespace orvd::vehicle_simulation
