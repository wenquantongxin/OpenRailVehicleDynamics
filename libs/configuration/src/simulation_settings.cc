#include "orvd/configuration/simulation_settings.h"

#include <cmath>
#include <format>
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

constexpr std::pair<integrators::BdfJacobianIncrementRule, std::string_view> kIncrementRules[] = {
    {integrators::BdfJacobianIncrementRule::kCvode, "cvode"},
    {integrators::BdfJacobianIncrementRule::kToleranceRatio, "tolerance_ratio"},
};

using AbsoluteTolerances = std::vector<std::pair<std::string_view, double>>;

void RequireValidOdeTolerances(const OdeIntegrationParameters& method, const AbsoluteTolerances& fields) {
    // One scalar per active field suffices before the full state layout is known.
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

void RequireValidMethodControls(const IntegrationParameters& parameters) {
    if (parameters.maximum_internal_steps_per_advance == 0)
        throw SimulationSettingsError(internal::kAdvanceBudget, "advance budget must be positive");
    const auto& method = parameters.method;
    if (const auto* step = internal::kStepSize.get(method); step && *step == 0)
        throw SimulationSettingsError(internal::kStepSize.name, "step size must be positive");
    if (const auto* newton = internal::kNewton.get(method)) {
        try {
            integrators::RequireValidNewtonIterationLimit(newton->maximum_iterations);
        } catch (const integrators::NewtonParameterError& error) {
            throw SimulationSettingsError(
                internal::NewtonParameterPath(error.family, error.field), error.what());
        }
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

std::string_view internal::JacobianIncrementRuleWord(integrators::BdfJacobianIncrementRule rule) {
    for (const auto& [value, word] : kIncrementRules)
        if (rule == value)
            return word;
    std::unreachable();
}

integrators::BdfJacobianIncrementRule internal::JacobianIncrementRuleFromWord(
    std::string_view word, std::string_view field) {
    for (const auto& [value, name] : kIncrementRules)
        if (word == name)
            return value;
    throw std::invalid_argument(std::format("{} must be '{}' or '{}' for BDF", field,
                                            kIncrementRules[0].second, kIncrementRules[1].second));
}

std::string internal::NewtonParameterPath(std::string_view family, std::string_view field) {
    return family.empty() ? "newton." + std::string(field)
                          : "newton.scales." + std::string(family) + "." + std::string(field);
}

void RequireValidIntegrationParameters(const IntegrationParameters& parameters) {
    RequireValidMethodControls(parameters);
    if (const auto* ode = internal::kOdeTolerances(parameters.method))
        RequireValidOdeTolerances(*ode, {});
}

void RequireValidIntegrationForStates(const IntegrationParameters& parameters,
                                      const IntegrationStateFamilies& states) {
    RequireValidMethodControls(parameters);
    if (const auto* ode = internal::kOdeTolerances(parameters.method)) {
        AbsoluteTolerances fields;
        for (const auto& field : internal::kAbsoluteTolerances) {
            if (!field.applies(states)) continue;
            const auto value = ode->*field.member;
            if (!value) throw SimulationSettingsError(field.name, "a positive tolerance is required");
            fields.emplace_back(field.name, *value);
        }
        RequireValidOdeTolerances(*ode, fields);
    } else if (const auto* newton = internal::kNewton.get(parameters.method)) {
        using namespace internal::newton_fields;
        VisitFamilies([&](const auto& family, const auto& fields) {
            if (!family.applies(states)) return;
            const auto& scales = newton->*family.member;
            for (const auto& [name, member] : fields) {
                const auto value = scales.*member;
                if (!value)
                    throw SimulationSettingsError(internal::NewtonParameterPath(family.name, name),
                                                  "a positive scale is required");
                if (!std::isfinite(*value) || *value <= 0)
                    throw SimulationSettingsError(internal::NewtonParameterPath(family.name, name),
                        std::format("scale must be positive and finite (value {})", *value));
            }
        });
    }
}

void RequireValidSimulationSettings(const SimulationSettings& settings,
                                    const IntegrationStateFamilies& states) {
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
    if (settings.core_count == 0)
        throw SimulationSettingsError("core_count", "core_count must be a positive integer");
    RequireValidIntegrationForStates(settings.integration, states);
    if (const auto* step = internal::kStepSize.get(settings.integration.method)) {
        const auto minimum_steps = duration / *step + (duration % *step != 0);
        if (minimum_steps > settings.integration.maximum_internal_steps_per_advance)
            throw SimulationSettingsError(internal::kAdvanceBudget,
                                          "the run requires at least " + std::to_string(minimum_steps) +
                                              " internal steps at the nominal step size");
    }
}

}  // namespace orvd::configuration
