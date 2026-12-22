#include "orvd/vehicle_simulation/passive_contact_observations.h"

#include <fstream>
#include <iomanip>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "simulation_result_columns.h"

namespace orvd::vehicle_simulation {
namespace {

void WriteObservationHeader(std::ofstream* output,
                            const configuration::AssembledVehicleSystem& assembled,
                            std::span<const std::string> representative_body_names,
                            std::span<const std::string> world_body_names) {
    WriteSampleColumns(*output);
    const auto* contact_plan = assembled.wheel_rail_contact_force_plan();
    for (int carrier = 0; carrier < contact_plan->carrier_count(); ++carrier)
        WriteQuantityColumns(*output, kBodyTrackColumns, contact_plan->carrier_name(carrier));
    for (int interface = 0; interface < contact_plan->interface_count();
         ++interface) {
        const auto name = contact_plan->interface_name(interface);
        WriteQuantityColumns(*output, kContactInterfaceColumns, name);
        WriteQuantityColumns(*output, kContactForceColumns, name);
        WriteQuantityColumns(*output, kPrimaryPatchColumns, name);
    }
    for (const auto& name : representative_body_names)
        WriteQuantityColumns(*output, kBodyTrackColumns, name);
    for (const auto& name : world_body_names)
        WriteQuantityColumns(*output, kWorldBodyColumns, name);
    *output << '\n';
}

void WriteObservation(std::ofstream* output,
                      const VehicleContactSample& observation) {
    *output << observation.sample_index << '\t'
            << observation.time_nanoseconds << '\t'
            << observation.time_seconds;
    for (const BodyTrackSample& carrier : observation.carriers) {
        *output << '\t' << carrier.track_station_meters << '\t'
                << carrier.lateral_meters << '\t' << carrier.yaw_radians;
    }
    for (const ContactInterfaceSample& interface :
         observation.interfaces) {
        *output << '\t'
                << interface
                       .rail_profile_reference_marker_track_station_meters
                << '\t' << interface.contact_patch_count << '\t'
                << interface.vertical_support_force_on_wheel_newtons << '\t'
                << interface.normal_force_newtons << '\t'
                << interface
                       .total_force_on_wheel_in_carrier_track_frame_newtons.x()
                << '\t'
                << interface
                       .total_force_on_wheel_in_carrier_track_frame_newtons.y()
                << '\t'
                << interface
                       .total_force_on_wheel_in_carrier_track_frame_newtons.z()
                << '\t' << interface.primary_patch_ordinal << '\t'
                << interface.primary_patch_normal_force_newtons << '\t'
                << interface
                       .primary_patch_longitudinal_force_on_wheel_in_contact_frame_newtons
                << '\t'
                << interface
                       .primary_patch_lateral_force_on_wheel_in_contact_frame_newtons;
    }
    for (const BodyTrackSample& body :
         observation.representative_bodies) {
        *output << '\t' << body.track_station_meters << '\t'
                << body.lateral_meters << '\t' << body.yaw_radians;
    }
    for (const auto& body : observation.world_bodies)
        WriteWorldBodyState(*output, body);
    *output << '\n';
}

}  // namespace

void PassiveContactSamples::WritePatchObservation(
    std::ostream& output, const ContactPatchSample& observation) const {
    const auto& patch = observation.patch;
    output << observation.sample_index << '\t'
            << observation.time_nanoseconds << '\t'
            << observation.time_seconds << '\t'
            << assembled_.wheel_rail_contact_force_plan()->interface_name(
                   static_cast<int>(observation.interface_ordinal))
            << '\t' << observation.patch_ordinal << '\t'
            << patch.normal_force_newtons << '\t'
            << patch.longitudinal_force_on_wheel_in_contact_frame_newtons
            << '\t' << patch.lateral_force_on_wheel_in_contact_frame_newtons
            << '\t' << patch.contact_frame_angle_radians << '\t'
            << patch.contact_point_in_carrier_track_frame_meters.x() << '\t'
            << patch.contact_point_in_carrier_track_frame_meters.y() << '\t'
            << patch.contact_point_in_carrier_track_frame_meters.z() << '\t'
            << patch.force_on_wheel_in_carrier_track_frame_newtons.x() << '\t'
            << patch.force_on_wheel_in_carrier_track_frame_newtons.y() << '\t'
            << patch.force_on_wheel_in_carrier_track_frame_newtons.z() << '\n';
}

void PassiveContactSamples::WriteTables(const std::filesystem::path& directory) const {
    const auto& assembled = assembled_;
    auto observation_output = OpenSimulationResultFile(directory / kObservationsFile);
    observation_output << std::setprecision(17);
    WriteObservationHeader(&observation_output, assembled, representative_body_names_, world_body_names_);
    for (const VehicleContactSample& observation : observations_) {
        WriteObservation(&observation_output, observation);
    }
    observation_output.close();

    auto patch_observation_output = OpenSimulationResultFile(directory / kContactPatchesFile);
    patch_observation_output << std::setprecision(17);
    WriteSampleColumns(patch_observation_output);
    patch_observation_output << '\t' << kInterfaceNameColumn << '\t' << kPatchOrdinalColumn;
    WriteQuantityColumns(patch_observation_output, kContactPatchColumns);
    patch_observation_output << '\n';
    for (const ContactPatchSample& observation :
         patch_observations_) {
        WritePatchObservation(patch_observation_output, observation);
    }
    patch_observation_output.close();

    if (!solver_patch_columns_.empty()) {
        // Row for row beside the patch table.
        auto output = OpenSimulationResultFile(directory / kContactSolverPatchesFile);
        output << std::setprecision(17);
        WriteSampleColumns(output);
        output << '\t' << kInterfaceNameColumn << '\t' << kPatchOrdinalColumn;
        WriteQuantityColumns(output, kContactPatchMomentColumns);
        for (const auto& column : solver_patch_columns_) output << '\t' << column.name;
        output << '\n';
        const std::size_t width = std::size(kContactPatchMomentColumns) + solver_patch_columns_.size();
        for (std::size_t row = 0; row < patch_observations_.size(); ++row) {
            const ContactPatchSample& observation = patch_observations_[row];
            output << observation.sample_index << '\t' << observation.time_nanoseconds << '\t'
                   << observation.time_seconds << '\t'
                   << assembled.wheel_rail_contact_force_plan()->interface_name(
                          static_cast<int>(observation.interface_ordinal))
                   << '\t' << observation.patch_ordinal;
            for (double value : std::span(solver_patch_values_).subspan(row * width, width))
                output << '\t' << value;
            output << '\n';
        }
        output.close();
    }

    springs_.WriteTables(directory);
}

}  // namespace orvd::vehicle_simulation
