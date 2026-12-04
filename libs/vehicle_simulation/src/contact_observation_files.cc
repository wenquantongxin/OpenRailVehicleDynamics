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
    const auto* contact_plan = assembled.contact_force_plan();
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

std::ofstream OpenForceElementTable(const std::filesystem::path& file,
                                    std::span<const ResultColumn> columns) {
    auto output = OpenSimulationResultFile(file);
    output << std::setprecision(17);
    WriteSampleColumns(output);
    output << '\t' << kElementNameColumn;
    WriteQuantityColumns(output, columns);
    output << '\n';
    return output;
}

}  // namespace

void PassiveContactSamples::WritePatchObservation(
    std::ostream& output, const ContactPatchSample& observation) const {
    const auto& patch = observation.patch;
    output << observation.sample_index << '\t'
            << observation.time_nanoseconds << '\t'
            << observation.time_seconds << '\t'
            << assembled_.contact_force_plan()->interface_name(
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
    const auto linear_count = static_cast<std::size_t>(
        assembled.force_plan().point_to_point_linear_spring_damper_count());
    const auto hysteretic_count =
        static_cast<std::size_t>(assembled.force_plan().point_to_point_hysteretic_spring_count());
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

    if (linear_count != 0) {
        auto output = OpenForceElementTable(directory / kLinearDampersFile, kLinearDamperColumns);
        for (std::size_t sample = 0; sample < observations_.size(); ++sample) {
            for (std::size_t element = 0; element < linear_count; ++element) {
                const auto& value = linear_observations_[sample * linear_count + element];
                output << sample << '\t' << observations_[sample].time_nanoseconds << '\t'
                       << observations_[sample].time_seconds << '\t'
                       << assembled.force_plan().point_to_point_linear_spring_damper_name(
                              static_cast<int>(element))
                       << '\t' << value.length_meters << '\t' << value.length_rate_meters_per_second
                       << '\t' << value.spring_force_newtons << '\t' << value.damping_force_newtons
                       << '\t' << value.force_newtons << '\n';
            }
        }
        output.close();
    }

    if (hysteretic_count != 0) {
        auto output = OpenForceElementTable(directory / kHystereticSpringsFile, kHystereticSpringColumns);
        for (std::size_t sample = 0; sample < observations_.size(); ++sample) {
            for (std::size_t element = 0; element < hysteretic_count; ++element) {
                const auto& value = hysteretic_observations_[sample * hysteretic_count + element];
                output << sample << '\t' << observations_[sample].time_nanoseconds << '\t'
                       << observations_[sample].time_seconds << '\t'
                       << assembled.force_plan().point_to_point_hysteretic_spring_name(
                              static_cast<int>(element))
                       << '\t' << value.length_meters << '\t' << value.length_rate_meters_per_second
                       << '\t' << value.spring_force_newtons << '\t'
                       << value.hysteresis_force_newtons << '\t' << value.force_newtons << '\n';
            }
        }
        output.close();
    }
}

}  // namespace orvd::vehicle_simulation
