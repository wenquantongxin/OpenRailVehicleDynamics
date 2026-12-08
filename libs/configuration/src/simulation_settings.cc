#include "orvd/configuration/simulation_settings.h"

#include <format>
#include <type_traits>
#include <utility>
#include <vector>

#include "integration_parameter_fields.h"
#include "orvd/configuration/simulation_sample_clock.h"

namespace orvd::configuration {
namespace {

constexpr std::pair<OdeIntegrationMethod, std::string_view> kOdeMethods[] = {
    {OdeIntegrationMethod::kCvodeBdf2, integrators::method_words::kCvodeBdf2},
    {OdeIntegrationMethod::kCvodeBdf5, integrators::method_words::kCvodeBdf5},
    {OdeIntegrationMethod::kRadau5, integrators::method_words::kRadau5},
};

void RequireValidOdeTolerances(const OdeIntegrationParameters& method, bool has_series_force_states,
                               bool has_tyre_states) {
    try {
        // One entry per active family suffices to check its scalar and locate a refusal.
        const auto tolerances = method.MakeErrorTolerances(1, 1, has_series_force_states, has_tyre_states);
        if (method.method == OdeIntegrationMethod::kRadau5)
            integrators::RequireValidRadau5Tolerances(tolerances);
    } catch (const integrators::ToleranceParameterError& error) {
        std::vector fields{internal::kPositionTolerance, internal::kVelocityTolerance};
        if (has_series_force_states) fields.push_back(internal::kForceTolerance);
        if (has_tyre_states) fields.push_back(internal::kTyreTolerance);
        const auto field = error.absolute_entry ? fields.at(static_cast<std::size_t>(*error.absolute_entry))
                                               : internal::kRelativeTolerance;
        throw SimulationSettingsError(field.name, std::format("{} (value {})", error.what(), method.*field.member));
    }
}

}  // namespace

integrators::ContinuousStateErrorTolerances OdeIntegrationParameters::MakeErrorTolerances(
    int position_count, int velocity_count, int series_force_state_count,
    int tyre_lateral_force_state_count) const {
    const int mechanical_size = position_count + velocity_count;
    Eigen::VectorXd absolute(mechanical_size + series_force_state_count + tyre_lateral_force_state_count);
    absolute.head(position_count).setConstant(generalized_position_absolute_tolerance);
    absolute.segment(position_count, velocity_count).setConstant(generalized_velocity_absolute_tolerance);
    absolute.segment(mechanical_size, series_force_state_count).setConstant(series_force_absolute_tolerance_newtons);
    absolute.tail(tyre_lateral_force_state_count).setConstant(tyre_lateral_force_absolute_tolerance_newtons);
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
                                       bool has_series_force_states, bool has_tyre_states) {
    if (parameters.maximum_internal_steps_per_advance == 0)
        throw SimulationSettingsError("maximum_internal_steps_per_advance",
                                      "advance budget must be positive");
    std::visit(
        [has_series_force_states, has_tyre_states](const auto& method) {
            if constexpr (requires { method.step_size_nanoseconds; }) {
                if (method.step_size_nanoseconds == 0)
                    throw SimulationSettingsError("step_size_nanoseconds",
                                                  "step size must be positive");
            } else {
                RequireValidOdeTolerances(method, has_series_force_states, has_tyre_states);
            }
            if constexpr (std::is_same_v<std::decay_t<decltype(method)>,
                                         NewmarkIntegrationParameters>) {
                try {
                    integrators::RequireValidNewtonParameters(method.newton, has_series_force_states);
                } catch (const integrators::NewtonParameterError& error) {
                    throw SimulationSettingsError(
                        internal::NewtonParameterPath(error.family, error.field), error.what());
                }
            }
        },
        parameters.method);
}

void RequireValidSimulationSettings(const SimulationSettings& settings,
                                    bool has_series_force_states, bool has_tyre_states) {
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
    RequireValidIntegrationParameters(settings.integration, has_series_force_states, has_tyre_states);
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
