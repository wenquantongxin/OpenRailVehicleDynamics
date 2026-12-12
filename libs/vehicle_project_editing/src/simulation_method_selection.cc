#include "simulation_settings_editing.h"

namespace orvd::vehicle_project_editing::internal {

bool SelectSimulationMethod(configuration::SimulationSettings& settings, std::string_view word) {
    auto& method = settings.integration.method;
    if (configuration::IntegrationMethodWord(method) == word)
        return false;

    // Step size and mechanical scales from the full-window evaluation in
    // docs/performance/integrator_evaluations/LINUX_X86_64_SINGLE_THREAD.md.
    constexpr std::uint64_t nominal_step_ns = 12'500;
    if (word == integrators::method_words::kNewmark) {
        constexpr integrators::CoordinateNewtonScales scales{1e-8, 1e-7, 1e-6, 10};
        method = configuration::NewmarkIntegrationParameters{
            nominal_step_ns, {12, scales, scales, scales, {0.01, 0.01, 1e5}, {1e-8, 1e-8, 3e4}}};
    } else if (word == integrators::method_words::kZhai) {
        method = configuration::ZhaiIntegrationParameters{nominal_step_ns};
    } else {
        const auto selected = configuration::OdeMethodFromWord(word);
        if (auto* ode = std::get_if<configuration::OdeIntegrationParameters>(&method))
            ode->method = selected;
        else
            method = configuration::OdeIntegrationParameters{selected, 1e-6, 1e-7, 1e-6, 0.1};
    }
    return true;
}

}  // namespace orvd::vehicle_project_editing::internal
