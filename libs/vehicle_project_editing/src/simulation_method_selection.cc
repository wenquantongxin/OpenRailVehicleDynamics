#include "simulation_settings_editing.h"

namespace orvd::vehicle_project_editing::internal {

bool SelectSimulationMethod(vehicle_project::VehicleProject& project, std::string_view word) {
    auto& method = project.simulation.integration.method;
    if (configuration::IntegrationMethodWord(method) == word)
        return false;

    // Step size and mechanical scales from the full-window evaluation in
    // docs/performance/integrator_evaluations/LINUX_X86_64_SINGLE_THREAD.md.
    constexpr std::uint64_t nominal_step_ns = 12'500;
    if (word == integrators::method_words::kNewmark) {
        constexpr integrators::CoordinateNewtonScales scales{1e-8, 1e-7, 1e-6, 10};
        configuration::NewmarkNewtonParameters newton{12, scales, scales, scales};
        const auto counts = CountForceStates(project);
        if (counts.series) newton.force = {0.01, 0.01, 1e5};
        if (counts.tyres) newton.tyre = {1e-8, 1e-8, 3e4};
        method = configuration::NewmarkIntegrationParameters{nominal_step_ns, newton};
    } else if (word == integrators::method_words::kZhai) {
        method = configuration::ZhaiIntegrationParameters{nominal_step_ns};
    } else {
        const auto selected = configuration::OdeMethodFromWord(word);
        if (auto* ode = std::get_if<configuration::OdeIntegrationParameters>(&method))
            ode->method = selected;
        else {
            configuration::OdeIntegrationParameters preset{selected, 1e-6, 1e-7, 1e-6};
            if (CountForceStates(project).series) preset.series_force_absolute_tolerance_newtons = 0.1;
            method = preset;
        }
    }
    return true;
}

}  // namespace orvd::vehicle_project_editing::internal
