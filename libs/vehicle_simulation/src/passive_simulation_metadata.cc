#include "passive_simulation_metadata.h"

#include <ostream>
#include <utility>

#include <nlohmann/json.hpp>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/integration_method_report.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/system_assembly/system_instance.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "simulation_failure_json.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {

nlohmann::json PassiveRunMetadata(const PassiveSimulationInputs& inputs,
                                  const configuration::AssembledVehicleSystem& assembled,
                                  const Eigen::Ref<const Eigen::VectorXd>& initial_state) {
    nlohmann::json numerical{
        {"coordinate_layout", ContinuousStateLayout(assembled.system(), initial_state)}};
    configuration::EncodeIntegrationMethodReport(numerical, inputs.settings.integration,
                                                  configuration::DescribeIntegrationStates(assembled.system()));
    nlohmann::json metadata{
        {"vehicle_name", inputs.vehicle_name},
        {"mechanical_definition_identifier", inputs.mechanical_definition_identifier},
        {"load_condition_identifier", inputs.load_condition_identifier},
        {"gravitational_acceleration_meters_per_second_squared",
         inputs.gravitational_acceleration_meters_per_second_squared},
        {"input_paths", {{"vehicle_project", inputs.project_file.string()},
                         {"orvd_data_root", inputs.data_root.string()}}},
        {"core_count", inputs.settings.core_count},
        {"terminal_time_nanoseconds", inputs.settings.duration_nanoseconds},
        {"sample_period_nanoseconds", inputs.settings.sample_period_nanoseconds},
        {"numerical_execution_contract", std::move(numerical)}};
    if (inputs.track) {
        const auto& track = *inputs.track;
        metadata["initial_longitudinal_velocities_meters_per_second"] =
            track.longitudinal_velocities_meters_per_second;
        metadata["track_irregularity_identifier"] = nullptr;
        if (const auto* identifier = std::get_if<std::string>(&track.external_irregularity))
            metadata["track_irregularity_identifier"] = *identifier;
        else if (const auto* manifest =
                     std::get_if<std::filesystem::path>(&track.external_irregularity))
            metadata["input_paths"]["irregularity_manifest"] = manifest->string();
    }
    if (inputs.wheel_rail) {
        metadata["wheel_profile_identifier"] = inputs.wheel_rail->wheel_profile_identifier;
        metadata["rail_profile_identifier"] = inputs.wheel_rail->rail_profile_identifier;
        metadata["contact_strategy_identifier"] =
            inputs.wheel_rail->wheel_rail_contact_strategy_identifier;
        metadata["nominal_rail_offsets_meters"] = inputs.nominal_rail_offsets_meters;
    }
    return metadata;
}

std::map<std::string, double> NominalRailOffsetsByInterface(
    const configuration::AssembledVehicleSystem& assembled,
    const system_assembly::SystemRuntimeContext& context) {
    std::map<std::string, double> offsets;
    if (const auto* contact = assembled.wheel_rail_contact_force_plan())
        for (int interface = 0; interface < contact->interface_count(); ++interface)
            offsets.emplace(contact->interface_name(interface),
                            context.nominal_rail_offsets_meters()[static_cast<std::size_t>(interface)]);
    return offsets;
}

std::optional<std::filesystem::path> RecordPassiveSimulationFailure(
    const std::filesystem::path& output_directory, const PassiveSimulationInputs& inputs,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state, const IntegrationFailure& failure) {
    return RecordIntegrationFailure(output_directory, failure,
                                   PassiveRunMetadata(inputs, assembled, initial_state));
}

nlohmann::json ContactObservationColumns(const forces::WheelRailContactForcePlan& contact) {
    const auto named_columns = [](const std::string& name, const auto& columns) {
        nlohmann::json fields;
        for (const auto& column : columns)
            fields[column.metadata_key] = name + '.' + column.name;
        return fields;
    };
    nlohmann::json carriers = nlohmann::json::array();
    nlohmann::json interfaces = nlohmann::json::array();
    for (int i = 0; i < contact.carrier_count(); ++i) {
        const std::string name(contact.carrier_name(i));
        auto fields = named_columns(name, kBodyTrackColumns);
        fields["name"] = name;
        fields["yaw_basis"] = "wheel_axle_heading_in_track_T_positive_right";
        carriers.push_back(std::move(fields));
    }
    for (int i = 0; i < contact.interface_count(); ++i) {
        const std::string name(contact.interface_name(i));
        auto fields = named_columns(name, kContactInterfaceColumns);
        fields["name"] = name;
        fields["force_columns"] = named_columns(name, kContactForceColumns);
        interfaces.push_back(std::move(fields));
    }
    return nlohmann::json{
        {"file", kObservationsFile},         {"row_join_key", kObservationJoinKey},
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
            "carrier-projection Track-T origin; rail material reference point R",
            "one row per patch in contact_patches.tsv",
            "maximum normal force; summary convenience only",
            wheel_rail_contact::kMaxContactPatches};
}

}  // namespace orvd::vehicle_simulation
