#include "simulation_settings_editing.h"

#include <ranges>
#include <variant>

#include "integration_parameter_fields.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"

namespace orvd::vehicle_project_editing {

bool internal::SelectSimulationMethod(vehicle_project::VehicleProject& project, std::string_view word) {
    auto& method = project.simulation.integration.method;
    if (configuration::IntegrationMethodWord(method) == word)
        return false;

    // Step size and mechanical scales from the full-window evaluation in
    // docs/performance/integrator_evaluations/LINUX_X86_64_SINGLE_THREAD.md.
    constexpr std::uint64_t nominal_step_ns = 12'500;
    if (word == integrators::method_words::kNewmark) {
        const auto states = ProjectIntegrationStates(project);
        configuration::NewmarkIntegrationParameters parameters{nominal_step_ns, {}};
        for (const auto& family : configuration::internal::newton_fields::kCoordinateFamilies) {
            if (family.applies(states))
                parameters.newton.*family.member = {1e-8, 1e-7, 1e-6, 10};
        }
        method = parameters;
    } else if (word == integrators::method_words::kZhai) {
        method = configuration::ZhaiIntegrationParameters{nominal_step_ns};
    } else {
        const auto selected = configuration::OdeMethodFromWord(word);
        if (auto* ode = std::get_if<configuration::OdeIntegrationParameters>(&method)) {
            ode->method = selected;
        } else {
            configuration::OdeIntegrationParameters parameters{selected, 1e-6};
            if (ProjectIntegrationStates(project).HasMechanicalCoordinates()) {
                parameters.generalized_position_absolute_tolerance = 1e-7;
                parameters.generalized_velocity_absolute_tolerance = 1e-6;
            }
            method = parameters;
        }
    }
    return true;
}

void VehicleProjectEditingSession::RestoreMethodParameters(configuration::IntegrationMethod& selected) const {
    if (selected.index() == project_.simulation.integration.method.index()) return;

    // The retained undo history supplies the last settings on the current edit path.
    for (const auto& step : std::views::reverse(undo_snapshots_)) {
        const auto& previous = step.project.simulation.integration.method;
        if (previous.index() != selected.index()) continue;
        if (auto* ode = std::get_if<configuration::OdeIntegrationParameters>(&selected)) {
            const auto requested = ode->method;
            *ode = std::get<configuration::OdeIntegrationParameters>(previous);
            ode->method = requested;
        } else {
            selected = previous;
        }
        return;
    }
}

}  // namespace orvd::vehicle_project_editing
