#pragma once

#include "orvd/configuration/simulation_settings.h"

namespace orvd::vehicle_project_editing::internal {

std::string_view SimulationPropertyForField(std::string_view field);

bool SelectSimulationMethod(configuration::SimulationSettings& settings, std::string_view method);

}  // namespace orvd::vehicle_project_editing::internal
