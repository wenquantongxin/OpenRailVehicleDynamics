#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "orvd/configuration/assembled_vehicle_contact_scenario.h"
#include "orvd/configuration/consist_definition.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/scene_observation/body_state.h"
#include "orvd/scene_observation/scene_frame.h"
#include "orvd/scene_observation/scene_topology.h"
#include "orvd/vehicle_simulation/passive_contact_observations.h"
#include "simulation_result_stream.h"
#include "orvd/scene_observation/track_sampling.h"
#include "orvd/scene_observation/wheel_spin_sampling.h"
#include "orvd/scene_record/scene_record_writer.h"
#include "orvd/track_geometry/track_geometry.h"
#include "orvd/vehicle_simulation/continuous_state_writer.h"
#include "qualification_integration_configuration.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "simulation_result_metadata.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "strict_floating_point_qualification.h"
#include "vehicle_qualification_runner_internal.h"

namespace orvd::dynamics_qualification::internal {
namespace {

using Clock = std::chrono::steady_clock;
using configuration::AssembledVehicleContactScenario;
using vehicle_simulation::CloseResultStream;
using vehicle_simulation::RejectSimulationResult;
constexpr double kVehicleReferenceTrackStationMeters = 0.0;

[[nodiscard]] double ElapsedSeconds(Clock::time_point begin,
                                    Clock::time_point end) {
    return std::chrono::duration<double>(end - begin).count();
}

[[nodiscard]] std::filesystem::path CanonicalExistingInput(
    const std::filesystem::path& input, std::string_view name) {
    std::error_code error;
    const std::filesystem::path resolved =
        std::filesystem::canonical(input, error);
    if (error) {
        RejectSimulationResult("could not resolve " + std::string(name) + " '" +
               input.string() + "': " + error.message());
    }
    return resolved;
}

[[nodiscard]] QualificationRunConfiguration ResolveInputPaths(
    const QualificationRunConfiguration& input) {
    QualificationRunConfiguration resolved = input;
    resolved.vehicle_definition_path = CanonicalExistingInput(
        input.vehicle_definition_path, "vehicle definition");
    resolved.resolved_startup_state_path = CanonicalExistingInput(
        input.resolved_startup_state_path, "resolved start-up state");
    resolved.track_geometry_path =
        CanonicalExistingInput(input.track_geometry_path, "track geometry");
    resolved.orvd_data_root =
        CanonicalExistingInput(input.orvd_data_root, "ORVD data root");
    if (input.consist_path) {
        resolved.consist_path = CanonicalExistingInput(*input.consist_path, "consist definition");
    }
    return resolved;
}

[[nodiscard]] std::string JsonString(std::string_view input) {
    std::ostringstream output;
    output << '"';
    constexpr char kHex[] = "0123456789abcdef";
    for (const unsigned char character : input) {
        switch (character) {
            case '"':
                output << "\\\"";
                break;
            case '\\':
                output << "\\\\";
                break;
            case '\b':
                output << "\\b";
                break;
            case '\f':
                output << "\\f";
                break;
            case '\n':
                output << "\\n";
                break;
            case '\r':
                output << "\\r";
                break;
            case '\t':
                output << "\\t";
                break;
            default:
                if (character < 0x20U) {
                    output << "\\u00" << kHex[character >> 4U]
                           << kHex[character & 0x0fU];
                } else {
                    output << static_cast<char>(character);
                }
                break;
        }
    }
    output << '"';
    return output.str();
}

// The optional scene record: the same dense samples and observation context
// the qualification observes, sampled once more as world-frame body states and
// a few named scalars. It adds no integrator stop and no RHS evaluation.
struct SceneRecordExport final {
    SceneRecordExport(const configuration::AssembledVehicleSystem& assembled,
                      const std::filesystem::path& directory,
                      scene_observation::SceneDescription description,
                      scene_record::SceneAssets assets)
        : sampler(assembled.model()),
          spin_sampler(assembled.model(), description.topology),
          wheel_body_slots(ResolveWheelBodySlots(description.topology)),
          writer(directory, std::move(description), std::move(assets),
                 spin_sampler.available()) {}

    [[nodiscard]] static std::vector<std::size_t> ResolveWheelBodySlots(
        const scene_observation::SceneTopology& topology) {
        std::vector<std::size_t> slots;
        for (const auto& wheel : topology.wheel_placements) {
            for (std::size_t slot = 0; slot < topology.bodies.size(); ++slot) {
                if (topology.bodies[slot].name == wheel.wheel_body_name) {
                    slots.push_back(slot);
                    break;
                }
            }
        }
        return slots;
    }

    scene_observation::BodyStateSampler sampler;
    scene_observation::WheelSpinAngleSampler spin_sampler;
    std::vector<std::size_t> wheel_body_slots;
    scene_record::SceneRecordWriter writer;
    // The largest wheel rotation, in radians, that the recorded angular
    // velocities imply between two consecutive samples. Above a half turn a
    // display cannot pick the rotation branch from the orientations alone.
    double maximum_wheel_rotation_between_samples_radians{0.0};
    double previous_sample_time_seconds{0.0};
    double minimum_carrier_station_meters{
        std::numeric_limits<double>::infinity()};
    double maximum_carrier_station_meters{
        -std::numeric_limits<double>::infinity()};
    double wall_seconds{0.0};
};

[[nodiscard]] std::string ReadVisualDefinitionText(
    const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::in | std::ios::binary);
    if (!input) {
        RejectSimulationResult("the scene record needs the parametric visual definition '" +
               path.string() + "', which could not be opened");
    }
    std::ostringstream text;
    text << input.rdbuf();
    return text.str();
}

[[nodiscard]] std::vector<scene_observation::ScalarDefinition> MakeSceneScalarDefinitions(
    const configuration::AssembledVehicleSystem& assembled,
    std::span<const std::string> representative_body_names) {
    using scene_observation::ScalarDefinition;
    constexpr const char* kDenseSample =
        "dense integrator sample replayed in a private observation context";
    constexpr const char* kCarrierTrackFrame =
        "Track-T at the body's projected station; +y right, +z down";
    std::vector<ScalarDefinition> definitions;
    const auto* contact_plan = assembled.contact_force_plan();
    const auto add_track_coordinates = [&](const std::string& body, bool carrier) {
        definitions.push_back(ScalarDefinition{
            body + ".track_station_meters", "m", "track inertial frame",
            "planar projected track station of the body origin",
            "seeded local centerline projection", kDenseSample});
        definitions.push_back(ScalarDefinition{
            body + ".lateral_meters", "m", kCarrierTrackFrame,
            "lateral position of the body origin",
            "body origin expressed in Track-T", kDenseSample});
        definitions.push_back(ScalarDefinition{
            body + ".yaw_radians", "rad", kCarrierTrackFrame,
            "heading in the Track-T plane; positive towards the right rail",
            carrier ? "atan2(-axle_x, axle_y), axle oriented towards Track-T +y" :
                      "atan2(forward_y, forward_x), body +x expressed in Track-T",
            kDenseSample});
    };
    for (int carrier = 0; carrier < contact_plan->carrier_count(); ++carrier) {
        add_track_coordinates(contact_plan->carrier_definition(carrier).body_name, true);
    }
    for (int interface = 0; interface < contact_plan->interface_count();
         ++interface) {
        const std::string name(contact_plan->interface_name(interface));
        definitions.push_back(ScalarDefinition{
            name + ".contact_patch_count", "1", "wheel-rail contact evaluation",
            "number of loaded contact patches",
            "wheel-rail contact evaluated at the sample state", kDenseSample});
        definitions.push_back(ScalarDefinition{
            name + ".vertical_support_force_on_wheel_newtons", "N",
            "Track-T at the carrier projection station; positive upward "
            "support",
            "vertical support force on the wheel",
            "minus the z component of the patch force total", kDenseSample});
        definitions.push_back(ScalarDefinition{
            name + ".normal_force_newtons", "N", "patch normal directions",
            "total normal force on the wheel", "sum over loaded patches",
            kDenseSample});
    }
    for (const std::string_view body : representative_body_names) {
        add_track_coordinates(std::string(body), false);
    }
    return definitions;
}

void FillSceneScalarValues(const vehicle_simulation::VehicleContactSample& observation,
                           scene_observation::ScalarValues* values) {
    values->values.clear();
    for (const vehicle_simulation::BodyTrackSample& carrier : observation.carriers) {
        values->values.push_back(carrier.track_station_meters);
        values->values.push_back(carrier.lateral_meters);
        values->values.push_back(carrier.yaw_radians);
    }
    for (const vehicle_simulation::ContactInterfaceSample& interface :
         observation.interfaces) {
        values->values.push_back(
            static_cast<double>(interface.contact_patch_count));
        values->values.push_back(
            interface.vertical_support_force_on_wheel_newtons);
        values->values.push_back(interface.normal_force_newtons);
    }
    for (const vehicle_simulation::BodyTrackSample& body :
         observation.representative_bodies) {
        values->values.push_back(body.track_station_meters);
        values->values.push_back(body.lateral_meters);
        values->values.push_back(body.yaw_radians);
    }
    values->statuses.assign(
        values->values.size(),
        static_cast<std::uint8_t>(scene_observation::ScalarStatus::kValid));
}

[[nodiscard]] scene_observation::SamplePhase SceneSamplePhase(
    std::size_t sample, std::size_t sample_count) {
    if (sample == 0) {
        return scene_observation::SamplePhase::kInitialAcceptedState;
    }
    if (sample + 1 == sample_count) {
        return scene_observation::SamplePhase::kAcceptedEndpoint;
    }
    return scene_observation::SamplePhase::kDenseIntermediateSample;
}

// Samples the line over the stations the carriers actually visited plus a
// margin that covers the vehicle's own length, so the short record carries
// its own track without describing the whole line.
void WriteSceneTrack(const configuration::AssembledVehicleSystem& assembled,
                     SceneRecordExport* scene_export) {
    constexpr double kMarginMeters = 25.0;
    constexpr double kSpacingMeters = 0.5;
    const auto* contact_plan = assembled.contact_force_plan();
    const double begin =
        scene_export->minimum_carrier_station_meters - kMarginMeters;
    const double end =
        scene_export->maximum_carrier_station_meters + kMarginMeters;
    if (!std::isfinite(begin) || !std::isfinite(end) || !(end > begin)) {
        RejectSimulationResult("the scene record observed no finite carrier station range");
    }
    const std::size_t count =
        static_cast<std::size_t>(std::floor((end - begin) / kSpacingMeters)) +
        1U;
    std::vector<double> stations(count);
    for (std::size_t index = 0; index < count; ++index) {
        stations[index] =
            begin + static_cast<double>(index) * kSpacingMeters;
    }
    const auto& left =
        contact_plan->pose_constants(wheel_rail_contact::WheelSide::kLeft);
    const auto& right =
        contact_plan->pose_constants(wheel_rail_contact::WheelSide::kRight);
    scene_observation::TrackSampleTable table;
    scene_observation::SampleTrackGeometry(
        contact_plan->track_geometry(), stations,
        scene_observation::RailDatumPlacement{
            left.rail_lateral_datum_meters, left.rail_vertical_datum_meters},
        scene_observation::RailDatumPlacement{
            right.rail_lateral_datum_meters, right.rail_vertical_datum_meters},
        table);
    scene_export->writer.WriteTrackSampleTable(table);
}

void RecordSceneSample(SceneRecordExport& scene_export,
                       const vehicle_simulation::VehicleContactSample& observation,
                       const multibody_model::MultibodyEvaluationContext& context,
                       std::size_t sample_count,
                       const configuration::AssembledVehicleSystem& assembled) {
    const auto sample = observation.sample_index;
    const Clock::time_point scene_begin = Clock::now();
    scene_observation::SceneFrame frame;
    frame.identity.time_seconds = observation.time_seconds;
    frame.identity.time_nanoseconds =
        static_cast<std::int64_t>(observation.time_nanoseconds);
    frame.identity.sample_index = static_cast<std::int64_t>(sample);
    frame.identity.phase =
        SceneSamplePhase(sample, sample_count);
    frame.bodies = scene_export.sampler.Sample(context);
    if (scene_export.spin_sampler.available()) {
        frame.wheel_spin_angles_radians.resize(
            scene_export.spin_sampler.wheel_count());
        scene_export.spin_sampler.Sample(
            context, frame.wheel_spin_angles_radians);
    }
    FillSceneScalarValues(observation, &frame.scalars);
    if (sample > 0) {
        const double interval =
            observation.time_seconds -
            scene_export.previous_sample_time_seconds;
        for (const std::size_t slot : scene_export.wheel_body_slots) {
            const auto& omega =
                frame.bodies[slot].angular_velocity_radians_per_second;
            const double rate = std::sqrt(omega[0] * omega[0] +
                                          omega[1] * omega[1] +
                                          omega[2] * omega[2]);
            scene_export.maximum_wheel_rotation_between_samples_radians =
                std::max(scene_export.maximum_wheel_rotation_between_samples_radians,
                         rate * interval);
        }
    }
    scene_export.previous_sample_time_seconds = observation.time_seconds;
    scene_export.writer.WriteFrame(frame);
    for (const vehicle_simulation::BodyTrackSample& carrier : observation.carriers) {
        scene_export.minimum_carrier_station_meters =
            std::min(scene_export.minimum_carrier_station_meters,
                     carrier.track_station_meters);
        scene_export.maximum_carrier_station_meters =
            std::max(scene_export.maximum_carrier_station_meters,
                     carrier.track_station_meters);
    }
    scene_export.wall_seconds +=
        ElapsedSeconds(scene_begin, Clock::now());
    if (sample + 1 == sample_count) {
        const Clock::time_point finish_begin = Clock::now();
        WriteSceneTrack(assembled, &scene_export);
        scene_export.writer.Close();
        scene_export.wall_seconds += ElapsedSeconds(finish_begin, Clock::now());
        if (!scene_export.spin_sampler.available() &&
            scene_export.maximum_wheel_rotation_between_samples_radians >
                0.5 * std::numbers::pi) {
            std::fprintf(
                stderr,
                "warning: the scene record samples wheel orientations up to "
                "%.3f rad apart and carries no unwrapped spin angles; a display "
                "cannot choose the spin branch between such samples\n",
                scene_export.maximum_wheel_rotation_between_samples_radians);
        }
    }
}

void WriteBoundaryUse(std::ofstream* output, std::string_view key,
                      const vehicle_simulation::TrackBoundaryUse& use, bool trailing_comma) {
    *output << "    " << JsonString(key) << ": ";
    if (!use.observed) {
        *output << "null";
    } else {
        *output << "{\"carrier_name\": " << JsonString(use.carrier_name)
                << ", \"sample_index\": " << use.sample_index
                << ", \"track_station_meters\": "
                << use.track_station_meters
                << ", \"definition_boundary_meters\": "
                << use.definition_boundary_meters << '}';
    }
    *output << (trailing_comma ? ",\n" : "\n");
}

nlohmann::json PhysicalObservationContract(
    const configuration::AssembledVehicleSystem& assembled) {
    nlohmann::json carriers = nlohmann::json::array();
    nlohmann::json interfaces = nlohmann::json::array();
    const auto& contact = *assembled.contact_force_plan();
    for (int i = 0; i < contact.carrier_count(); ++i) {
        const std::string name(contact.carrier_name(i));
        carriers.push_back({{"name", name},
                            {"station_column", name + ".track_station_meters"},
                            {"lateral_column", name + ".lateral_meters"},
                            {"yaw_column", name + ".yaw_radians"},
                            {"yaw_basis", "wheel_axle_heading_in_track_T_positive_right"}});
    }
    for (int i = 0; i < contact.interface_count(); ++i) {
        const std::string name(contact.interface_name(i));
        const std::string prefix = name + ".";
        interfaces.push_back({{"name", name},
            {"station_column", prefix + "rail_profile_reference_marker_track_station_meters"},
            {"patch_count_column", prefix + "contact_patch_count"},
            {"normal_force_column", prefix + "normal_force_newtons"},
            {"support_force_column", prefix + "vertical_support_force_on_wheel_newtons"},
            {"force_columns", {{"x", prefix + "total_force_on_wheel_in_carrier_track_frame_x_newtons"},
                               {"y", prefix + "total_force_on_wheel_in_carrier_track_frame_y_newtons"},
                               {"z", prefix + "total_force_on_wheel_in_carrier_track_frame_z_newtons"}}}});
    }
    return {{"schema_identifier", "orvd.qualification_physical_observations.v1"},
            {"file", "observations.tsv"},
            {"row_join_key", {"sample_index", "time_nanoseconds"}},
            {"time_seconds_role", "audit_only"},
            {"force_frame", "carrier_projection_track_T"},
            {"carriers", std::move(carriers)}, {"interfaces", std::move(interfaces)}};
}

void WriteMetadata(const std::filesystem::path& path,
                   const QualificationRunConfiguration& configuration,
                   const VehicleQualificationRecipe& recipe,
                   const nlohmann::json& numerical_metadata,
                   const configuration::ResolvedStartupState& startup,
                   const configuration::AssembledVehicleSystem& assembled,
                   const orvd::configuration::SimulationSampleClock& clock, const vehicle_simulation::TrackBoundaryUse& before,
                   const vehicle_simulation::TrackBoundaryUse& after,
                   std::span<const std::size_t> longest_zero_contact_runs) {
    nlohmann::json longitudinal_velocities = nlohmann::json::object();
    for (const auto& instance : assembled.instance_bindings()) {
        for (const auto& body : startup.free_body_startup_states) {
            longitudinal_velocities[configuration::QualifyVehicleName(instance.instance_name,
                                                                      body.body_name)] =
                body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second
                    .x();
        }
    }
    std::ofstream output(path, std::ios::out | std::ios::trunc);
    if (!output) {
        RejectSimulationResult("could not open '" + path.string() + "'");
    }
    output << std::setprecision(17)
           << "{\n"
           << "  \"completed\": true,\n"
           << "  \"artifact_schema_identifier\": "
           << JsonString("orvd.passive_vehicle_qualification.v2") << ",\n"
           << "  \"qualification_vehicle_recipe\": "
           << JsonString(recipe.vehicle_label) << ",\n"
           << "  \"vehicle_name\": "
           << JsonString(startup.vehicle_binding.vehicle_name) << ",\n"
           << "  \"mechanical_definition_identifier\": "
           << JsonString(
                  startup.vehicle_binding.mechanical_definition_identifier)
           << ",\n"
           << "  \"load_condition_identifier\": "
           << JsonString(startup.load_condition_identifier) << ",\n"
           << "  \"wheel_profile_identifier\": "
           << JsonString(startup.wheel_rail_binding.wheel_profile_identifier)
           << ",\n"
           << "  \"rail_profile_identifier\": "
           << JsonString(startup.wheel_rail_binding.rail_profile_identifier)
           << ",\n"
           << "  \"contact_strategy_identifier\": "
           << JsonString(startup.wheel_rail_binding
                             .wheel_rail_contact_strategy_identifier)
           << ",\n"
           << "  \"track_irregularity_identifier\": ";
    if (configuration.track_irregularity_identifier.has_value()) {
        output << JsonString(*configuration.track_irregularity_identifier);
    } else {
        output << "null";
    }
    output << ",\n"
           << "  \"initial_longitudinal_velocities_meters_per_second\": "
           << longitudinal_velocities.dump() << ",\n"
           << "  \"vehicle_layout_reference_track_station_meters\": "
           << kVehicleReferenceTrackStationMeters << ",\n"
           << "  \"input_paths\": {\n"
           << "    \"vehicle_definition\": "
           << JsonString(configuration.vehicle_definition_path.string()) << ",\n"
           << "    \"resolved_startup_state\": "
           << JsonString(configuration.resolved_startup_state_path.string()) << ",\n"
           << "    \"track_geometry\": " << JsonString(configuration.track_geometry_path.string())
           << ",\n"
           << "    \"orvd_data_root\": " << JsonString(configuration.orvd_data_root.string());
    if (configuration.consist_path) {
        output << ",\n    \"consist\": " << JsonString(configuration.consist_path->string());
    }
    output << "\n"
           << "  },\n"
           << "  \"assembled_state_and_force_layout\": {\n"
           << "    \"generalized_position_count\": "
           << assembled.model().num_generalized_positions() << ",\n"
           << "    \"generalized_velocity_count\": "
           << assembled.model().num_generalized_velocities() << ",\n"
           << "    \"series_force_state_count\": "
           << assembled.force_plan().series_spring_damper_force_state_count() << ",\n"
           << "    \"vehicle_body_wrench_count\": " << assembled.force_plan().body_wrench_count()
           << ",\n"
           << "    \"contact_body_wrench_count\": "
           << assembled.contact_force_plan()->body_wrench_count() << "\n"
           << "  },\n"
           << "  \"continuous_state_observation_contract\": "
           << vehicle_simulation::ContinuousStateObservationContract(clock).dump() << ",\n"
           << "  \"physical_observation_contract\": "
           << PhysicalObservationContract(assembled).dump() << ",\n"
           << "  \"numerical_execution_contract\": {\n";
    for (const auto& [key, value] : numerical_metadata.items()) {
        output << "    " << JsonString(key) << ": ";
        // Preserve the existing scalar double text contract (17 digits).
        if (value.is_number_float()) output << value.get<double>();
        else output << value.dump();
        output << ",\n";
    }
    output
           << "    \"floating_point_compilation_contract\": {\n"
           << "      \"identifier\": "
           << JsonString(kStrictFloatingPointSemanticsIdentifier) << ",\n"
           << "      \"cmake_external_flag_audit_passed\": true,\n"
           << "      \"compile_command_audit_enabled\": true,\n"
           << "      \"fast_math_macro_defined\": false,\n"
           << "      \"finite_math_only_enabled\": false,\n"
           << "      \"build_type\": "
           << JsonString(kQualificationBuildType) << ",\n"
           << "      \"compiler_id\": "
           << JsonString(kQualificationCxxCompilerId) << ",\n"
           << "      \"compiler_version\": "
           << JsonString(kQualificationCxxCompilerVersion) << "\n"
           << "    }\n"
           << "  },\n"
           << "  \"sample_period_nanoseconds\": "
           << clock.sample_period_nanoseconds() << ",\n"
           << "  \"terminal_time_nanoseconds\": "
           << clock.terminal_time_nanoseconds() << ",\n"
           << "  \"sample_count\": " << clock.sample_count() << ",\n"
           << "  \"base_track_definition_interval_meters\": ["
           << assembled.contact_force_plan()
                  ->track_geometry()
                  .start_track_station_meters()
           << ", "
           << assembled.contact_force_plan()
                  ->track_geometry()
                  .end_track_station_meters()
           << "],\n"
           << "  \"contact_observation_contract\": {\n"
           << "    \"interface_totals_frame\": \"carrier-projection "
              "Track-T axes\",\n"
           << "    \"contact_point_origin\": \"carrier-projection "
              "Track-T origin; compliant wheel-surface point P\",\n"
           << "    \"local_tangential_forces\": \"one row per patch in "
              "contact_patches.tsv\",\n"
           << "    \"primary_patch_rule\": \"maximum normal force; "
              "summary convenience only\",\n"
           << "    \"maximum_returned_patch_count\": "
           << wheel_rail_contact::kMaxContactPatches << "\n"
           << "  },\n"
           << "  \"boundary_use\": {\n";
    WriteBoundaryUse(&output, "before_definition_interval", before, true);
    WriteBoundaryUse(&output, "after_definition_interval", after, false);
    output << "  },\n"
           << "  \"longest_zero_contact_run_samples\": [";
    for (std::size_t index = 0; index < longest_zero_contact_runs.size();
         ++index) {
        output << (index == 0 ? "" : ", ")
               << longest_zero_contact_runs[index];
    }
    output << "]\n}\n";
    CloseResultStream(&output, path);
}

void WritePerformance(const std::filesystem::path& path,
                      const QualificationRunSummary& summary) {
    const nlohmann::json result{
        {"integrator_recipe_identifier", summary.integrator_recipe_identifier},
        {"advance_wall_seconds", summary.advance_wall_seconds},
        {"observation_wall_seconds", summary.observation_wall_seconds},
        {"scene_record_frame_count", summary.scene_record_frame_count},
        {"scene_record_wall_seconds", summary.scene_record_wall_seconds},
        {"data_and_metadata_write_wall_seconds", summary.data_and_metadata_write_wall_seconds},
        {"numerical_timings", vehicle_simulation::IntegrationTimingsToJson(summary.numerical_timings)},
        {"integration_work", vehicle_simulation::IntegrationWorkToJson(summary.integration_work)}};
    std::ofstream output(path, std::ios::out | std::ios::trunc);
    if (!output) RejectSimulationResult("could not open '" + path.string() + "'");
    output << result.dump(2) << '\n';
    CloseResultStream(&output, path);
}

void ReportBoundaryWarning(std::string_view side, const vehicle_simulation::TrackBoundaryUse& use) {
    if (!use.observed) {
        return;
    }
    std::fprintf(
        stderr,
        "warning: the base-track asset definition interval %.*s side was "
        "used; straight continuation along the boundary three-dimensional "
        "tangent is active and track irregularity is suppressed outside the "
        "definition interval (first carrier=%s, sample=%llu, station=%.17g "
        "m, boundary=%.17g m)\n",
        static_cast<int>(side.size()), side.data(), use.carrier_name.c_str(),
        static_cast<unsigned long long>(use.sample_index),
        use.track_station_meters, use.definition_boundary_meters);
}

}  // namespace

QualificationRunSummary RunVehicleQualification(
    const QualificationRunConfiguration& run_configuration,
    const VehicleQualificationRecipe& recipe) {
    if (run_configuration.consist_path && run_configuration.publish_scene_record) {
        throw std::invalid_argument("--consist cannot be combined with --scene-record");
    }
    if (run_configuration.consist_path && recipe.prepare_contact == nullptr) {
        throw std::invalid_argument("this qualification recipe does not accept a consist");
    }
    if (recipe.track_irregularity_requirement ==
            TrackIrregularityRequirement::kRequired &&
        (!run_configuration.track_irregularity_identifier.has_value() ||
         run_configuration.track_irregularity_identifier->empty())) {
        throw std::invalid_argument(
            std::string(recipe.vehicle_label) +
            " dynamics qualification: track-irregularity identifier is "
            "empty");
    }
    if (recipe.track_irregularity_requirement ==
            TrackIrregularityRequirement::kForbidden &&
        run_configuration.track_irregularity_identifier.has_value()) {
        throw std::invalid_argument(
            std::string(recipe.vehicle_label) +
            " dynamics qualification: a track irregularity was supplied to "
            "the explicit no-track-irregularity recipe");
    }
    const configuration::SimulationSampleClock sample_clock(run_configuration.duration_nanoseconds,
                                                          run_configuration.sample_period_nanoseconds);
    const std::vector<double> sample_times =
        sample_clock.MakeSampleTimesSeconds();
    const QualificationRunConfiguration resolved_run_configuration =
        ResolveInputPaths(run_configuration);
    const auto integration_request =
        run_configuration.integration_config_path.transform(ReadIntegrationConfiguration);
    vehicle_simulation::RequireFailureResultDestinationAvailable(resolved_run_configuration.output_directory);
    vehicle_simulation::SimulationResultDirectory output_directory(
        resolved_run_configuration.output_directory);

    const auto vehicle = configuration::LoadVehicleDefinitionFromJsonFile(
        resolved_run_configuration.vehicle_definition_path);
    const auto startup =
        configuration::LoadResolvedStartupStateFromJsonFile(
            resolved_run_configuration.resolved_startup_state_path);
    auto line = configuration::LoadTrackGeometryFromJsonFile(
        resolved_run_configuration.track_geometry_path);
    std::unique_ptr<wheel_rail_contact::TrackIrregularityField> irregularity;
    if (resolved_run_configuration.track_irregularity_identifier.has_value()) {
        irregularity =
            std::make_unique<wheel_rail_contact::TrackIrregularityField>(
                configuration::LoadTrackIrregularityFieldFromDataRoot(
                    resolved_run_configuration.orvd_data_root,
                    *resolved_run_configuration
                         .track_irregularity_identifier));
    }
    const auto cross_section = configuration::LoadTrackCrossSectionFromJsonFile(
        resolved_run_configuration.orvd_data_root / recipe.cross_section_path);
    std::unique_ptr<AssembledVehicleContactScenario> scenario;
    if (resolved_run_configuration.consist_path) {
        const auto consist =
            configuration::LoadConsistDefinition(*resolved_run_configuration.consist_path);
        auto contact = recipe.prepare_contact(
            vehicle, startup, resolved_run_configuration.orvd_data_root, cross_section);
        scenario = configuration::AssembleConsistContactScenario(
            vehicle, startup, consist, std::move(contact), std::move(line),
            kVehicleReferenceTrackStationMeters, std::move(irregularity));
    } else {
        scenario = recipe.assemble_scenario(
            vehicle, startup, std::move(line), resolved_run_configuration.orvd_data_root,
            cross_section, kVehicleReferenceTrackStationMeters, std::move(irregularity));
    }
    auto& assembled = scenario->vehicle_system();
    auto& accepted = scenario->initial_context().context();
    const int vehicle_count = static_cast<int>(assembled.instance_bindings().size());
    const auto linear_count = static_cast<std::size_t>(
        assembled.force_plan().point_to_point_linear_spring_damper_count());
    const auto hysteretic_count =
        static_cast<std::size_t>(assembled.force_plan().point_to_point_hysteretic_spring_count());
    if (assembled.model().num_generalized_positions() !=
            vehicle_count * recipe.expected_generalized_position_count ||
        assembled.model().num_generalized_velocities() !=
            vehicle_count * recipe.expected_generalized_velocity_count ||
        assembled.force_plan().series_spring_damper_force_state_count() !=
            vehicle_count * recipe.expected_series_force_state_count ||
        assembled.force_plan().body_wrench_count() !=
            vehicle_count * recipe.expected_vehicle_wrench_count +
                2 * static_cast<int>(linear_count + hysteretic_count)) {
        RejectSimulationResult(std::string(recipe.vehicle_label) +
               " assembled state or vehicle-wrench topology differs from "
               "its typed qualification recipe");
    }
    std::vector<std::string> representative_body_names;
    representative_body_names.reserve(assembled.instance_bindings().size() *
                                      recipe.representative_body_names.size());
    for (const auto& instance : assembled.instance_bindings()) {
        for (const auto local_name : recipe.representative_body_names) {
            representative_body_names.push_back(
                configuration::QualifyVehicleName(instance.instance_name, local_name));
        }
    }
    if (accepted.time_seconds() != 0.0 || sample_times.front() != 0.0) {
        RejectSimulationResult("the qualification clock and resolved context must start at "
               "exactly zero seconds");
    }
    Eigen::VectorXd initial_continuous_state(
        assembled.system().continuous_state_size());
    assembled.system().CopyContinuousState(accepted,
                                           initial_continuous_state);

    auto numerics = ResolveIntegrationConfiguration(
        integration_request, assembled, initial_continuous_state,
        configuration::OdeIntegrationParameters{recipe.default_integration_recipe,
                                                recipe.relative_tolerance,
                                                recipe.generalized_position_absolute_tolerance,
                                                recipe.generalized_velocity_absolute_tolerance,
                                                recipe.series_force_absolute_tolerance_newtons});
    numerics.metadata["execution_conditions_at_start"] =
        vehicle_simulation::CaptureExecutionConditions(
            *assembled.contact_force_plan());
    auto failure_metadata = numerics.metadata;
    failure_metadata["input_paths"] = {
        {"vehicle_definition", resolved_run_configuration.vehicle_definition_path.string()},
        {"resolved_startup_state", resolved_run_configuration.resolved_startup_state_path.string()},
        {"track_geometry", resolved_run_configuration.track_geometry_path.string()},
        {"orvd_data_root", resolved_run_configuration.orvd_data_root.string()}};
    if (resolved_run_configuration.consist_path) {
        failure_metadata["input_paths"]["consist"] =
            resolved_run_configuration.consist_path->string();
    }
    failure_metadata["qualification_vehicle_recipe"] = recipe.vehicle_label;
    failure_metadata["sample_period_nanoseconds"] = run_configuration.sample_period_nanoseconds;
    failure_metadata["track_irregularity_identifier"] =
        run_configuration.track_irregularity_identifier
            ? nlohmann::json(*run_configuration.track_irregularity_identifier) : nlohmann::json(nullptr);
    vehicle_simulation::VehicleIntegration integration(
        std::move(numerics.configuration), assembled, accepted, sample_clock.terminal_time_seconds(),
        numerics.metadata.at("integrator_recipe_identifier").get_ref<const std::string&>(),
        vehicle_simulation::SimulationFailureArchive{resolved_run_configuration.output_directory,
                                                 std::move(failure_metadata)});
    const auto method_identifier = integration.method_identifier();
    auto trajectory = integration.AdvancePassiveWindow(sample_times, initial_continuous_state);

    const vehicle_simulation::PassiveContactObservationPlan observation_plan(
        *scenario, representative_body_names);
    std::optional<SceneRecordExport> scene_export;
    if (run_configuration.publish_scene_record) {
        const std::filesystem::path visual_definition_path =
            resolved_run_configuration.vehicle_definition_path.parent_path() /
            "visualization" / "visual_definition.json";
        scene_export.emplace(
            assembled, output_directory.working_path() / "scene_record",
            scene_observation::SceneDescription{
                .topology = observation_plan.scene_topology(),
                .scalar_definitions =
                    MakeSceneScalarDefinitions(assembled, representative_body_names),
                .nominal_sample_period_seconds =
                    static_cast<double>(sample_clock.sample_period_nanoseconds()) * 1e-9},
            scene_record::SceneAssets{.visual_definition_json =
                                          ReadVisualDefinitionText(visual_definition_path)});
    }

    std::function<void(const vehicle_simulation::VehicleContactSample&,
                       const multibody_model::MultibodyEvaluationContext&)> consume_sample;
    if (scene_export) {
        consume_sample = [&](const auto& observation, const auto& context) {
            RecordSceneSample(*scene_export, observation, context,
                              sample_clock.sample_count(), assembled);
        };
    }
    const auto contact_samples = observation_plan.Replay(
        accepted, sample_clock, sample_times, trajectory.sampled_states, consume_sample);

    QualificationRunSummary summary(method_identifier);
    if (method_identifier == "cvode_bdf2") summary.maximum_bdf_order = 2;
    if (method_identifier == "cvode_bdf5") summary.maximum_bdf_order = 5;
    summary.sample_count = sample_clock.sample_count();
    summary.advance_wall_seconds =
        integration.timings().advance_wall_seconds;
    summary.observation_wall_seconds =
        contact_samples.observation_wall_seconds;
    if (scene_export.has_value()) {
        summary.scene_record_frame_count = scene_export->writer.frame_count();
        summary.scene_record_wall_seconds = scene_export->wall_seconds;
    }
    summary.integration_work = integration.ledger();
    summary.numerical_timings = integration.timings();
    summary.terminal_continuous_state = std::move(trajectory.accepted_terminal_state);
    summary.used_before_track_definition_interval =
        contact_samples.before_definition_interval.observed;
    summary.used_after_track_definition_interval =
        contact_samples.after_definition_interval.observed;

    const Clock::time_point write_begin = Clock::now();
    vehicle_simulation::WriteContinuousStates(
        output_directory.working_path() / "continuous_states.tsv",
        sample_clock, sample_times, trajectory.sampled_states,
        assembled.model().num_generalized_positions(),
        assembled.model().num_generalized_velocities(),
        assembled.force_plan().series_spring_damper_force_state_count());

    contact_samples.WriteTables(output_directory.working_path());

    WriteMetadata(output_directory.working_path() / "metadata.json",
                  resolved_run_configuration, recipe, numerics.metadata,
                  startup, assembled,
                  sample_clock, contact_samples.before_definition_interval,
                  contact_samples.after_definition_interval,
                  contact_samples.longest_zero_contact_runs);
    const Clock::time_point write_end = Clock::now();
    summary.data_and_metadata_write_wall_seconds =
        ElapsedSeconds(write_begin, write_end);
    WritePerformance(output_directory.working_path() / "performance.json", summary);
    const std::filesystem::path complete_path =
        output_directory.working_path() / "COMPLETE";
    std::ofstream complete(complete_path, std::ios::out | std::ios::trunc);
    if (!complete) {
        RejectSimulationResult("could not open '" + complete_path.string() + "'");
    }
    complete << summary.sample_count << " samples\n";
    CloseResultStream(&complete, complete_path);
    output_directory.Publish();

    ReportBoundaryWarning("left", contact_samples.before_definition_interval);
    ReportBoundaryWarning("right", contact_samples.after_definition_interval);
    return summary;
}

}  // namespace orvd::dynamics_qualification::internal
