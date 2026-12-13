#pragma once

#include "orvd/configuration/assemble_vehicle_multibody_model.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project_editing::internal {

template <typename Model>
configuration::IntegrationStateFamilies ProjectIntegrationStates(const Model& model) {
    auto states = configuration::DescribeIntegrationStates(model.vehicle_definition);
    for (const auto& instance : model.subsystems)
        states += ProjectIntegrationStates(instance.model);
    return states;
}

std::string_view SimulationPropertyForField(std::string_view field);

bool SelectSimulationMethod(vehicle_project::VehicleProject& project, std::string_view method);

}  // namespace orvd::vehicle_project_editing::internal
