#include "orvd/configuration/simulation_settings.h"

#include <span>
#include <type_traits>
#include <utility>

#include "integration_parameter_fields.h"
#include "orvd/configuration/simulation_sample_clock.h"

namespace orvd::configuration {
namespace {

constexpr std::pair<OdeIntegrationMethod, std::string_view> kOdeMethods[] = {
    {OdeIntegrationMethod::kCvodeBdf2, integrators::method_words::kCvodeBdf2},
    {OdeIntegrationMethod::kCvodeBdf5, integrators::method_words::kCvodeBdf5},
    {OdeIntegrationMethod::kRadau5, integrators::method_words::kRadau5},
};

void RequireValidOdeTolerances(const OdeIntegrationParameters& method, bool has_series_force_states) {
    const auto absolute_fields = std::span(internal::kOdeTolerances).subspan(1);
    try {
        // One entry per active family suffices to check its scalar and locate a refusal.
        const auto tolerances = method.MakeErrorTolerances(1, 1, has_series_force_states ? 1 : 0);
        if (method.method == OdeIntegrationMethod::kRadau5)
            integrators::RequireValidRadau5Tolerances(tolerances);
    } catch (const integrators::ToleranceParameterError& error) {
        const auto field = error.absolute_entry ? absolute_fields[*error.absolute_entry].name
                                                : internal::kOdeTolerances.front().name;
        throw SimulationSettingsError(std::string(field), error.what());
    }
}

}  // namespace

integrators::ContinuousStateErrorTolerances OdeIntegrationParameters::MakeErrorTolerances(
    int position_count, int velocity_count, int series_force_state_count) const {
    Eigen::VectorXd absolute(position_count + velocity_count + series_force_state_count);
    absolute.head(position_count).setConstant(generalized_position_absolute_tolerance);
    absolute.segment(position_count, velocity_count).setConstant(generalized_velocity_absolute_tolerance);
    absolute.tail(series_force_state_count).setConstant(series_force_absolute_tolerance_newtons);
    return {relative_tolerance, std::move(absolute)};
}

SimulationSettingsError::SimulationSettingsError(std::string name, std::string reason)
    : std::invalid_argument(std::move(reason)), field(std::move(name)) {}

std::string_view IntegrationMethodWord(const IntegrationMethod& method) {
    if (const auto* ode = std::get_if<OdeIntegrationParameters>(&method)) {
        for (const auto& [value, word] : kOdeMethods)
            if (value == ode->method)
                return word;
        std::unreachable();
    }
    return std::holds_alternative<NewmarkIntegrationParameters>(method)
               ? integrators::method_words::kNewmark : integrators::method_words::kZhai;
}

OdeIntegrationMethod OdeMethodFromWord(std::string_view word) {
    for (const auto& [value, name] : kOdeMethods)
        if (word == name)
            return value;
    throw std::invalid_argument("unknown integration method '" + std::string(word) + "'");
}

std::string internal::NewtonParameterPath(std::string_view family, std::string_view field) {
    return family.empty() ? "newton." + std::string(field)
                          : "newton.scales." + std::string(family) + "." + std::string(field);
}

void RequireValidIntegrationParameters(const IntegrationParameters& parameters,
                                       bool include_series_force_parameters) {
    if (parameters.maximum_internal_steps_per_advance == 0)
        throw SimulationSettingsError("maximum_internal_steps_per_advance",
                                      "advance budget must be positive");
    std::visit(
        [include_series_force_parameters](const auto& method) {
            if constexpr (requires { method.step_size_nanoseconds; }) {
                if (method.step_size_nanoseconds == 0)
                    throw SimulationSettingsError("step_size_nanoseconds",
                                                  "step size must be positive");
            } else {
                RequireValidOdeTolerances(method, include_series_force_parameters);
            }
            if constexpr (std::is_same_v<std::decay_t<decltype(method)>,
                                         NewmarkIntegrationParameters>) {
                try {
                    integrators::RequireValidNewtonParameters(method.newton, include_series_force_parameters);
                } catch (const integrators::NewtonParameterError& error) {
                    throw SimulationSettingsError(
                        internal::NewtonParameterPath(error.family, error.field), error.what());
                }
            }
        },
        parameters.method);
}

void RequireValidSimulationSettings(const SimulationSettings& settings,
                                    bool has_series_force_states) {
    std::uint64_t duration;
    try {
        duration =
            SimulationSampleClock(settings.duration_nanoseconds, settings.sample_period_nanoseconds)
                .terminal_time_nanoseconds();
    } catch (const SampleClockError& error) {
        throw SimulationSettingsError(error.input == SampleClockError::Input::kTerminalTime
                                          ? "duration_nanoseconds"
                                          : "sample_period_nanoseconds",
                                      error.what());
    }
    if (settings.frame_period_nanoseconds <= 0)
        throw SimulationSettingsError("frame_period_nanoseconds",
                                      "playback frame interval must be positive");
    RequireValidIntegrationParameters(settings.integration, has_series_force_states);
    std::visit(
        [&](const auto& method) {
            if constexpr (requires { method.step_size_nanoseconds; }) {
                const auto step = method.step_size_nanoseconds;
                const auto minimum_steps = duration / step + (duration % step != 0);
                if (minimum_steps > settings.integration.maximum_internal_steps_per_advance)
                    throw SimulationSettingsError("maximum_internal_steps_per_advance",
                                                  "the run requires at least " +
                                                      std::to_string(minimum_steps) +
                                                      " internal steps at the nominal step size");
            }
        },
        settings.integration.method);
}

}  // namespace orvd::configuration
