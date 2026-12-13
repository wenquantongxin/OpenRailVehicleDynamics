#include "qualification_integration_configuration.h"

#include "integration_parameter_fields.h"
#include "orvd/configuration/integration_method_report.h"
#include "orvd/vehicle_simulation/simulation_result_metadata.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "simulation_settings_json.h"

namespace orvd::dynamics_qualification {
namespace {
using Json = nlohmann::json;

[[noreturn]] void Invalid(const std::string& message) {
    throw std::invalid_argument("qualification integration configuration: " + message);
}

}  // namespace

configuration::IntegrationParameters ReadIntegrationConfiguration(
    const std::filesystem::path& path) {
    using namespace configuration::strict_json;
    auto object = ParseStrictJson(ReadWholeFile(path, "integration configuration"));
    RequireObject(object, "$");
    if (!object.contains("schema_version") || !object.at("schema_version").is_number_integer() ||
        object.at("schema_version") != 1)
        throw std::invalid_argument("integration configuration: expected schema_version 1");
    object.erase("schema_version");
    if (!object.contains("maximum_internal_steps_per_advance"))
        object["maximum_internal_steps_per_advance"] =
            integrators::kDefaultMaximumInternalStepsPerAdvance;
    auto parameters = configuration::internal::DecodeIntegrationParameters(object, "$");
    // Only the assembled system determines which internal state scales apply.
    RequireValidIntegrationParameters(parameters, /*has_series_force_states=*/false,
                                      /*has_tyre_states=*/false);
    return parameters;
}

Json RequestMetadata(const std::optional<configuration::IntegrationParameters>& request,
                     const system_assembly::SystemInternalStateLayout& states) {
    Json result{{"integration_configuration_schema_version", 1},
                {"maximum_internal_steps_per_advance",
                 integrators::kDefaultMaximumInternalStepsPerAdvance}};
    for (const auto& field : configuration::internal::kRequiredOdeTolerances)
        result[field.name] = nullptr;
    for (const char* field :
         {"integrator_recipe_identifier", "maximum_bdf_order", "step_size_nanoseconds",
          "step_size_seconds", "newton"})
        result[field] = nullptr;
    if (request) {
        configuration::EncodeIntegrationMethodReport(result, *request, states);
    }
    return result;
}

ResolvedIntegrationConfiguration ResolveIntegrationConfiguration(
    const std::optional<configuration::IntegrationParameters>& request,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state,
    const configuration::OdeIntegrationParameters& scenario_defaults) {
    const auto& system = assembled.system();
    const auto& states = system.internal_state_layout();
    Json metadata = RequestMetadata(request, states);
    if (initial_physical_state.size() != system.continuous_state_size() ||
        !initial_physical_state.allFinite())
        Invalid("invalid initial physical state size or value");
    metadata["coordinate_layout"] =
        Json::parse(vehicle_simulation::SerializeContinuousStateLayout(assembled, initial_physical_state));
    const auto selected = request.value_or(configuration::IntegrationParameters{
        scenario_defaults, integrators::kDefaultMaximumInternalStepsPerAdvance});
    if (!request) {
        configuration::EncodeIntegrationMethodReport(metadata, selected, states);
    }
    try {
        return {vehicle_simulation::MakeVehicleIntegrationConfiguration(selected, system),
                std::move(metadata)};
    } catch (const configuration::SimulationSettingsError& error) {
        Invalid(error.field + ": " + error.what());
    }
}

}  // namespace orvd::dynamics_qualification
