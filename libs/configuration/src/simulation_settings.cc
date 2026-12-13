#include "orvd/configuration/simulation_settings.h"

#include <cmath>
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
    // One scalar per active field suffices before the full state layout is known.
    std::vector<std::pair<std::string_view, double>> fields;
    const auto add = [&](const auto& field, bool active) {
        if (!active) return;
        const auto value = method.*field.member;
        if (!value) throw SimulationSettingsError(field.name, "a positive tolerance is required");
        fields.emplace_back(field.name, *value);
    };
    fields.emplace_back(internal::kPositionTolerance.name, method.generalized_position_absolute_tolerance);
    fields.emplace_back(internal::kVelocityTolerance.name, method.generalized_velocity_absolute_tolerance);
    add(internal::kForceTolerance, has_series_force_states);
    add(internal::kTyreTolerance, has_tyre_states);
    Eigen::VectorXd absolute(fields.size());
    for (std::size_t i = 0; i < fields.size(); ++i)
        absolute[i] = fields[i].second;
    try {
        const integrators::ContinuousStateErrorTolerances tolerances(method.relative_tolerance, std::move(absolute));
        if (method.method == OdeIntegrationMethod::kRadau5)
            integrators::RequireValidRadau5Tolerances(tolerances);
    } catch (const integrators::ToleranceParameterError& error) {
        const auto [name, value] = error.absolute_entry
            ? fields.at(static_cast<std::size_t>(*error.absolute_entry))
            : std::pair<std::string_view, double>{internal::kRelativeTolerance.name, method.relative_tolerance};
        throw SimulationSettingsError(std::string(name), std::format("{} (value {})", error.what(), value));
    }
}

}  // namespace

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
                const auto& solver = method.newton;
                try {
                    integrators::RequireValidNewtonCoordinates(
                        solver.maximum_iterations, solver.translation, solver.angle, solver.quaternion);
                } catch (const integrators::NewtonParameterError& error) {
                    throw SimulationSettingsError(
                        internal::NewtonParameterPath(error.family, error.field), error.what());
                }
                using namespace internal::newton_fields;
                const auto check_scales = [&](const auto& family) {
                    const auto& scales = solver.*family.member;
                    for (const auto& [name, member] : kForceScales) {
                        const auto value = scales.*member;
                        if (!value)
                            throw SimulationSettingsError(internal::NewtonParameterPath(family.name, name),
                                                          "a positive scale is required");
                        if (!std::isfinite(*value) || *value <= 0)
                            throw SimulationSettingsError(internal::NewtonParameterPath(family.name, name),
                                std::format("scale must be positive and finite (value {})", *value));
                    }
                };
                if (has_series_force_states) check_scales(kForce);
                if (has_tyre_states) check_scales(kTyre);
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
