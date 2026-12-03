#include "orvd/vehicle_simulation/passive_contact_observations.h"

#include <fstream>
#include <iomanip>

#include "orvd/vehicle_simulation/simulation_result_directory.h"
#include "simulation_result_error.h"

namespace orvd::vehicle_simulation {
namespace {

void WriteObservationHeader(std::ofstream* output,
                            const configuration::AssembledVehicleSystem& assembled,
                            std::span<const std::string> representative_body_names) {
    *output << "sample_index\ttime_nanoseconds\ttime_seconds";
    const auto* contact_plan = assembled.contact_force_plan();
    for (int carrier = 0; carrier < contact_plan->carrier_count(); ++carrier) {
        const std::string name(contact_plan->carrier_name(carrier));
        *output << '\t' << name << ".track_station_meters"
                << '\t' << name << ".lateral_meters"
                << '\t' << name << ".yaw_radians";
    }
    for (int interface = 0; interface < contact_plan->interface_count();
         ++interface) {
        const std::string name(contact_plan->interface_name(interface));
        *output << '\t' << name
                << ".rail_profile_reference_marker_track_station_meters"
                << '\t' << name << ".contact_patch_count"
                << '\t' << name
                << ".vertical_support_force_on_wheel_newtons"
                << '\t' << name << ".normal_force_newtons"
                << '\t' << name
                << ".total_force_on_wheel_in_carrier_track_frame_x_newtons"
                << '\t' << name
                << ".total_force_on_wheel_in_carrier_track_frame_y_newtons"
                << '\t' << name
                << ".total_force_on_wheel_in_carrier_track_frame_z_newtons"
                << '\t' << name << ".primary_patch_ordinal"
                << '\t' << name << ".primary_patch_normal_force_newtons"
                << '\t' << name
                << ".longitudinal_force_on_wheel_newtons"
                << '\t' << name << ".lateral_force_on_wheel_newtons";
    }
    for (const std::string_view name : representative_body_names) {
        *output << '\t' << name << ".track_station_meters"
                << '\t' << name << ".lateral_meters"
                << '\t' << name << ".yaw_radians";
    }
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
    *output << '\n';
}

void WritePatchObservationHeader(std::ofstream* output) {
    *output
        << "sample_index\ttime_nanoseconds\ttime_seconds\tinterface_name"
        << "\tpatch_ordinal"
        << "\tnormal_force_newtons"
        << "\tlongitudinal_force_on_wheel_in_contact_frame_newtons"
        << "\tlateral_force_on_wheel_in_contact_frame_newtons"
        << "\tcontact_frame_angle_radians"
        << "\tcontact_point_in_carrier_track_frame_x_meters"
        << "\tcontact_point_in_carrier_track_frame_y_meters"
        << "\tcontact_point_in_carrier_track_frame_z_meters"
        << "\tforce_on_wheel_in_carrier_track_frame_x_newtons"
        << "\tforce_on_wheel_in_carrier_track_frame_y_newtons"
        << "\tforce_on_wheel_in_carrier_track_frame_z_newtons\n";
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
    const std::filesystem::path observation_path =
        directory / "observations.tsv";
    std::ofstream observation_output(observation_path,
                                     std::ios::out | std::ios::trunc);
    if (!observation_output) {
        RejectSimulationResult("could not open '" + observation_path.string() + "'");
    }
    observation_output << std::setprecision(17);
    WriteObservationHeader(&observation_output, assembled, representative_body_names_);
    for (const VehicleContactSample& observation : observations_) {
        WriteObservation(&observation_output, observation);
    }
    CloseResultStream(observation_output, observation_path);

    const std::filesystem::path patch_observation_path =
        directory / "contact_patches.tsv";
    std::ofstream patch_observation_output(
        patch_observation_path, std::ios::out | std::ios::trunc);
    if (!patch_observation_output) {
        RejectSimulationResult("could not open '" + patch_observation_path.string() + "'");
    }
    patch_observation_output << std::setprecision(17);
    WritePatchObservationHeader(&patch_observation_output);
    for (const ContactPatchSample& observation :
         patch_observations_) {
        WritePatchObservation(patch_observation_output, observation);
    }
    CloseResultStream(patch_observation_output, patch_observation_path);

    if (linear_count != 0) {
        const auto path =
            directory / "point_to_point_linear_spring_dampers.tsv";
        std::ofstream output(path, std::ios::out | std::ios::trunc);
        if (!output)
            RejectSimulationResult("could not open '" + path.string() + "'");
        output << std::setprecision(17)
               << "sample_index\ttime_nanoseconds\ttime_seconds\telement_name"
                  "\tlength_meters\tlength_rate_meters_per_second"
                  "\tspring_force_newtons\tdamping_force_newtons\tforce_newtons\n";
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
        CloseResultStream(output, path);
    }

    if (hysteretic_count != 0) {
        const auto path = directory / "point_to_point_hysteretic_springs.tsv";
        std::ofstream output(path, std::ios::out | std::ios::trunc);
        if (!output)
            RejectSimulationResult("could not open '" + path.string() + "'");
        output << std::setprecision(17)
               << "sample_index\ttime_nanoseconds\ttime_seconds\telement_name"
                  "\tlength_meters\tlength_rate_meters_per_second"
                  "\tspring_force_newtons\thysteresis_force_newtons\tforce_newtons\n";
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
        CloseResultStream(output, path);
    }
}

}  // namespace orvd::vehicle_simulation
