#include "vehicle_qualification_runner_internal.h"

#include <memory>
#include <utility>

#include "orvd/configuration/irw_wheel_rail_contact.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace orvd::dynamics_qualification::internal {

configuration::MechanicalAssemblyInput ResolveQualificationAssemblyInput(
    QualificationVehicle vehicle, const std::filesystem::path& vehicle_definition_path,
    const configuration::ResolvedStartupState& startup,
    const std::filesystem::path& track_geometry_path, const std::filesystem::path& data_root,
    const std::optional<std::string>& irregularity_identifier,
    const std::optional<std::filesystem::path>& consist_path) {
    auto document = consist_path ? vehicle_project::ReadProjectDocument(*consist_path, data_root)
                                 : vehicle_project::ProjectDocument{};
    auto& root = document.model;
    const auto vehicle_directory = vehicle == QualificationVehicle::kGz18 ? "gz18" : "irw";
    auto record = configuration::LoadVehicleContactRecordFromJsonFile(
        data_root / "vehicle_library" / vehicle_directory / "contact_record.json", data_root);
    const auto& binding = startup.wheel_rail_binding;
    record.RequireStartupBinding(binding);

    vehicle_project::SubsystemDefinition vehicle_model;
    if (consist_path)
        vehicle_model = root.subsystems.at(0).model;
    else
        vehicle_model.contact_declaration = std::move(record.declaration);
    vehicle_model.vehicle_definition =
        configuration::LoadVehicleDefinitionFromJsonFile(vehicle_definition_path);
    vehicle_model.initial_state = vehicle_project::ProjectInitialState::FromResolvedStartup(
        vehicle_model.vehicle_definition, vehicle_model.contact_declaration.value().carriers, startup);
    if (consist_path) {
        for (auto& instance : root.subsystems) {
            instance.model = vehicle_model;
            vehicle_project::ApplyDeclaredInstanceInitialValues(document, instance);
        }
    } else {
        root = std::move(vehicle_model);
    }

    configuration::MechanicalAssemblyTrack track{
        configuration::LoadTrackGeometryRecordFromJsonFile(track_geometry_path),
        configuration::LoadTrackCrossSectionFromJsonFile(
            data_root / "track_library/cross_sections/standard_gauge.json"),
        nullptr};
    if (irregularity_identifier)
        track.irregularity = std::make_shared<wheel_rail_contact::TrackIrregularityField>(
            configuration::LoadTrackIrregularityFieldFromDataRoot(data_root,
                                                                *irregularity_identifier));
    auto input = vehicle_project::ResolveProjectAssemblyInput(
        root, startup.gravitational_acceleration_meters_per_second_squared, std::move(track),
        configuration::MechanicalContactSettings{
            std::move(record.wheel), std::move(record.computation), binding.rail_profile_identifier,
            startup.rail_profile_reference_vertical_offset_meters});
    if (vehicle == QualificationVehicle::kIrw)
        input.active_torque_couples = configuration::IrwActiveTorqueCouples();
    return input;
}

}  // namespace orvd::dynamics_qualification::internal
