#pragma once

#include "orvd/configuration/simulation_settings.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project_editing::internal {

template <typename Model>
std::size_t SeriesForceElementCount(const Model& model) {
    const auto& definition = model.vehicle_definition;
    auto count = definition.series_spring_viscous_dampers.size() +
                 definition.point_to_point_series_spring_bilinear_dampers.size();
    for (const auto& instance : model.subsystems)
        count += SeriesForceElementCount(*instance.model);
    return count;
}

std::string_view SimulationPropertyForField(std::string_view field);

bool SelectSimulationMethod(configuration::SimulationSettings& settings, std::string_view method);

}  // namespace orvd::vehicle_project_editing::internal
