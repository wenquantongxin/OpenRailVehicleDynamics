#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"

#include <utility>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project {

VehicleProject MakeVehicleProject(
    configuration::VehicleDefinition vehicle_definition,
    configuration::SimulationSettings simulation,
    std::optional<configuration::VehicleContactRecord> contact_record) {
    VehicleProject project{.vehicle_definition = std::move(vehicle_definition),
                           .simulation = std::move(simulation)};
    if (contact_record) {
        project.contact_record.emplace(std::move(*contact_record));
    }
    VisitInitialRecordKinds([&project]<typename Kind>(Kind) {
        if (const auto* records = Kind::Records(project)) {
            for (const auto& record : *records) {
                AddDefaultInitialRecord<Kind>(project, record);
            }
        }
    });
    return project;
}

}  // namespace orvd::vehicle_project
