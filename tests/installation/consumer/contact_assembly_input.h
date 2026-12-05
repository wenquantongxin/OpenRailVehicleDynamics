#pragma once

#include <utility>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/load_vehicle_contact_record.h"

namespace orvd::test {

inline configuration::MechanicalAssemblyInput ContactAssemblyInput(
    const configuration::VehicleDefinition& vehicle,
    const configuration::ResolvedStartupState& startup,
    const configuration::VehicleContactRecord& contact,
    configuration::MechanicalAssemblyTrack track) {
    configuration::MechanicalAssemblyInput input{};
    auto& block = input.blocks.emplace_back();
    block.mechanics = vehicle;
    block.contact = contact.declaration;
    block.free_bodies.assign(startup.free_body_startup_states.begin(),
                             startup.free_body_startup_states.end());
    block.revolute_joints = startup.revolute_joint_startup_states;
    block.ball_rpy_joints = startup.ball_rpy_joint_startup_states;
    block.series_spring_viscous_dampers = startup.series_spring_viscous_damper_force_states;
    block.point_to_point_series_spring_bilinear_dampers =
        startup.point_to_point_series_spring_bilinear_damper_force_states;
    block.translational_spring_dampers = startup.translational_spring_damper_nominal_forces;
    block.wheel_pair_target_support_forces = startup.wheel_pair_target_support_forces;
    input.gravitational_acceleration_meters_per_second_squared =
        startup.gravitational_acceleration_meters_per_second_squared;
    input.track = std::move(track);
    input.contact = configuration::MechanicalContactSettings{
        contact.wheel, contact.computation, startup.wheel_rail_binding.rail_profile_identifier,
        startup.rail_profile_reference_vertical_offset_meters};
    return input;
}

inline configuration::VehicleContactRecord ReferenceContact(const std::filesystem::path& data_root,
                                                            const char* directory) {
    return configuration::LoadVehicleContactRecordFromJsonFile(
        data_root / "vehicle_library" / directory / "contact_record.json", data_root);
}

}  // namespace orvd::test
