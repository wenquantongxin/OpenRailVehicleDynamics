#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"

#include <utility>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project {

VehicleProject MakeVehicleProject(configuration::VehicleDefinition vehicle_definition) {
    VehicleProject project{.vehicle_definition = std::move(vehicle_definition)};
    VisitInitialPositionKinds([&project]<typename Kind>(Kind) {
        for (const auto& record : *Kind::Records(project)) {
            AddDefaultInitialPosition<Kind>(project, record);
        }
    });
    return project;
}

}  // namespace orvd::vehicle_project
