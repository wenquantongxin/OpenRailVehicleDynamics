#pragma once

#include "orvd/configuration/simulation_settings.h"
#include "orvd/configuration/vehicle_definition.h"

namespace orvd::vehicle_project_editing::internal {

inline std::size_t SeriesForceElementCount(const configuration::VehicleDefinition& definition) {
    return definition.series_spring_viscous_dampers.size() +
           definition.point_to_point_series_spring_bilinear_dampers.size();
}

std::string_view SimulationPropertyForField(std::string_view field);

bool SelectSimulationMethod(configuration::SimulationSettings& settings, std::string_view method);

}  // namespace orvd::vehicle_project_editing::internal
