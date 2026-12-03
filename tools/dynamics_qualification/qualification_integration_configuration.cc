#include "qualification_integration_configuration.h"

#include "qualification_state_layout.h"
#include "simulation_settings_json.h"

namespace orvd::dynamics_qualification {
namespace {
using Json = nlohmann::json;

[[noreturn]] void Invalid(const std::string& message) {
    throw std::invalid_argument("qualification integration configuration: " + message);
}

void SetMethodMetadata(const configuration::IntegrationParameters& parameters, Json& metadata) {
    configuration::RequireValidIntegrationParameters(parameters);
    auto fields = configuration::internal::EncodeIntegrationParameters(parameters);
    metadata["integrator_recipe_identifier"] = fields.at("method");
    fields.erase("method");
    metadata.update(fields);
    if (const auto* ode =
            std::get_if<configuration::OdeIntegrationParameters>(&parameters.method)) {
        if (ode->method != configuration::OdeIntegrationMethod::kRadau5)
            metadata["maximum_bdf_order"] =
                ode->method == configuration::OdeIntegrationMethod::kCvodeBdf2 ? 2 : 5;
    } else {
        metadata["step_size_seconds"] = fields.at("step_size_nanoseconds").get<double>() * 1e-9;
    }
}

integrators::ContinuousStateErrorTolerances PhysicalTolerances(
    const system_assembly::SystemInstance& system, double relative, double position,
    double velocity, double force) {
    Eigen::VectorXd absolute(system.continuous_state_size());
    const auto q = system.generalized_positions_state_range();
    const auto v = system.generalized_velocities_state_range();
    const auto z = system.series_spring_damper_force_state_range();
    absolute.segment(q.start(), q.size()).setConstant(position);
    absolute.segment(v.start(), v.size()).setConstant(velocity);
    absolute.segment(z.start(), z.size()).setConstant(force);
    return {relative, std::move(absolute)};
}

auto MakeOdeMethodConfiguration(configuration::OdeIntegrationMethod recipe,
                                integrators::ContinuousStateErrorTolerances tolerances)
    -> integrators::SystemIntegrationMethodConfiguration {
    switch (recipe) {
        case configuration::OdeIntegrationMethod::kCvodeBdf2:
            return integrators::CvodeBdf2Configuration{std::move(tolerances)};
        case configuration::OdeIntegrationMethod::kCvodeBdf5:
            return integrators::CvodeBdf5Configuration{std::move(tolerances)};
        case configuration::OdeIntegrationMethod::kRadau5:
            return integrators::Radau5Configuration{std::move(tolerances)};
    }
    Invalid("unsupported ODE preset");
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
    RequireValidIntegrationParameters(parameters);
    return parameters;
}

Json RequestMetadata(const std::optional<configuration::IntegrationParameters>& request) {
    Json result{{"integration_configuration_schema_version", 1},
                {"maximum_internal_steps_per_advance",
                 integrators::kDefaultMaximumInternalStepsPerAdvance}};
    for (const char* field :
         {"relative_tolerance", "generalized_position_absolute_tolerance",
          "generalized_velocity_absolute_tolerance", "series_force_absolute_tolerance_newtons",
          "integrator_recipe_identifier", "maximum_bdf_order", "step_size_nanoseconds",
          "step_size_seconds", "newton"})
        result[field] = nullptr;
    if (request)
        SetMethodMetadata(*request, result);
    return result;
}

ResolvedIntegrationConfiguration ResolveIntegrationConfiguration(
    const std::optional<configuration::IntegrationParameters>& request,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state,
    const configuration::OdeIntegrationParameters& scenario_defaults) {
    Json metadata = RequestMetadata(request);
    const auto& system = assembled.system();
    if (initial_physical_state.size() != system.continuous_state_size() ||
        !initial_physical_state.allFinite())
        Invalid("invalid initial physical state size or value");
    metadata["coordinate_layout"] =
        BuildQualificationStateLayout(assembled, initial_physical_state);
    const auto selected = request.value_or(configuration::IntegrationParameters{
        scenario_defaults, integrators::kDefaultMaximumInternalStepsPerAdvance});
    const auto budget = selected.maximum_internal_steps_per_advance;
    if (const auto* newmark =
            std::get_if<configuration::NewmarkIntegrationParameters>(&selected.method)) {
        const double step_seconds = metadata.at("step_size_seconds").get<double>();
        return {integrators::SystemIntegrationConfiguration{
                    integrators::NewmarkConfiguration{step_seconds, newmark->newton}, budget},
                std::move(metadata)};
    }
    if (std::holds_alternative<configuration::ZhaiIntegrationParameters>(selected.method)) {
        const double step_seconds = metadata.at("step_size_seconds").get<double>();
        return {integrators::SystemIntegrationConfiguration{
                    integrators::ZhaiConfiguration{step_seconds}, budget},
                std::move(metadata)};
    }
    const auto& ode = std::get<configuration::OdeIntegrationParameters>(selected.method);
    if (!request)
        SetMethodMetadata(selected, metadata);
    return {integrators::SystemIntegrationConfiguration{
                MakeOdeMethodConfiguration(
                    ode.method, PhysicalTolerances(system, ode.relative_tolerance,
                                                   ode.generalized_position_absolute_tolerance,
                                                   ode.generalized_velocity_absolute_tolerance,
                                                   ode.series_force_absolute_tolerance_newtons)),
                budget},
            std::move(metadata)};
}

}  // namespace orvd::dynamics_qualification
