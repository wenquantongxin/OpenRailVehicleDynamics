#pragma once

#include "orvd/configuration/simulation_settings.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project_editing::internal {

struct ForceStateCounts {
    std::size_t series;
    std::size_t tyres;
};

template <typename Model>
ForceStateCounts CountForceStates(const Model& model) {
    const auto& definition = model.vehicle_definition;
    ForceStateCounts counts{
        definition.series_spring_viscous_dampers.size() +
            definition.point_to_point_series_spring_bilinear_dampers.size(),
        definition.tyre_road_contacts.size()};
    for (const auto& instance : model.subsystems) {
        const auto child = CountForceStates(instance.model);
        counts.series += child.series;
        counts.tyres += child.tyres;
    }
    return counts;
}

std::string_view SimulationPropertyForField(std::string_view field);

bool SelectSimulationMethod(configuration::SimulationSettings& settings, std::string_view method);

}  // namespace orvd::vehicle_project_editing::internal
