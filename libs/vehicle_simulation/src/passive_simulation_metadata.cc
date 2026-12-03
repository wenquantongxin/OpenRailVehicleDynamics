#include "passive_simulation_metadata.h"

#include <ostream>

#include <nlohmann/json.hpp>

#include "orvd/configuration/integration_method_report.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "simulation_failure_json.h"

namespace orvd::vehicle_simulation {

nlohmann::json PassiveRunMetadata(const PassiveSimulationInputs& inputs,
                                  const configuration::AssembledVehicleSystem& assembled,
                                  const Eigen::Ref<const Eigen::VectorXd>& initial_state) {
    nlohmann::json numerical{{"coordinate_layout", ContinuousStateLayout(assembled, initial_state)}};
    configuration::EncodeIntegrationMethodReport(numerical, inputs.settings.integration);
    nlohmann::json metadata{
        {"vehicle_name", inputs.vehicle_name},
        {"mechanical_definition_identifier", inputs.mechanical_definition_identifier},
        {"load_condition_identifier", inputs.load_condition_identifier},
        {"gravitational_acceleration_meters_per_second_squared",
         inputs.gravitational_acceleration_meters_per_second_squared},
        {"input_paths", {{"vehicle_project", inputs.project_file.string()},
                         {"orvd_data_root", inputs.data_root.string()}}},
        {"simulation_settings_source", "$.simulation"},
        {"terminal_time_nanoseconds", inputs.settings.duration_nanoseconds},
        {"sample_period_nanoseconds", inputs.settings.sample_period_nanoseconds},
        {"numerical_execution_contract", std::move(numerical)}};
    if (inputs.track) {
        const auto& track = *inputs.track;
        metadata["vehicle_layout_reference_track_station_meters"] = track.layout_station_meters;
        metadata["initial_longitudinal_velocities_meters_per_second"] =
            track.longitudinal_velocities_meters_per_second;
        metadata["track_irregularity_identifier"] = nullptr;
        if (const auto* identifier = std::get_if<std::string>(&track.irregularity))
            metadata["track_irregularity_identifier"] = *identifier;
        else if (const auto* manifest = std::get_if<std::filesystem::path>(&track.irregularity))
            metadata["input_paths"]["irregularity_manifest"] = manifest->string();
        else if (const auto* spectrum = std::get_if<ProjectSpectrumLocation>(&track.irregularity))
            metadata["irregularity_spectrum_source"] = spectrum->property;
    }
    if (inputs.wheel_rail) {
        metadata["wheel_profile_identifier"] = inputs.wheel_rail->wheel_profile_identifier;
        metadata["rail_profile_identifier"] = inputs.wheel_rail->rail_profile_identifier;
        metadata["contact_strategy_identifier"] =
            inputs.wheel_rail->wheel_rail_contact_strategy_identifier;
    }
    return metadata;
}

std::optional<std::filesystem::path> RecordPassiveSimulationFailure(
    const std::filesystem::path& output_directory, const PassiveSimulationInputs& inputs,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state, const IntegrationFailure& failure) {
    return RecordIntegrationFailure(output_directory, failure, [&] {
        return PassiveRunMetadata(inputs, assembled, initial_state);
    });
}

nlohmann::json ContactObservationColumns(const forces::WheelRailContactForcePlan& contact) {
    nlohmann::json carriers = nlohmann::json::array();
    nlohmann::json interfaces = nlohmann::json::array();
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
        interfaces.push_back(
            {{"name", name},
             {"station_column", prefix + "rail_profile_reference_marker_track_station_meters"},
             {"patch_count_column", prefix + "contact_patch_count"},
             {"normal_force_column", prefix + "normal_force_newtons"},
             {"support_force_column", prefix + "vertical_support_force_on_wheel_newtons"},
             {"force_columns",
              {{"x", prefix + "total_force_on_wheel_in_carrier_track_frame_x_newtons"},
               {"y", prefix + "total_force_on_wheel_in_carrier_track_frame_y_newtons"},
               {"z", prefix + "total_force_on_wheel_in_carrier_track_frame_z_newtons"}}}});
    }
    return nlohmann::json{
        {"file", "observations.tsv"},        {"row_join_key", {"sample_index", "time_nanoseconds"}},
        {"time_seconds_role", "audit_only"}, {"force_frame", "carrier_projection_track_T"},
        {"carriers", std::move(carriers)},   {"interfaces", std::move(interfaces)}};
}

void WriteContactObservationColumns(std::ostream& output,
                                    const forces::WheelRailContactForcePlan& contact,
                                    std::optional<std::string_view> schema_identifier) {
    auto columns = ContactObservationColumns(contact);
    if (schema_identifier)
        columns["schema_identifier"] = *schema_identifier;
    output << columns.dump();
}

ContactPatchConvention DescribeContactPatchConvention() {
    return {"carrier-projection Track-T axes",
            "carrier-projection Track-T origin; compliant wheel-surface point P",
            "one row per patch in contact_patches.tsv",
            "maximum normal force; summary convenience only",
            wheel_rail_contact::kMaxContactPatches};
}

}  // namespace orvd::vehicle_simulation
