#pragma once

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::vehicle_simulation::test {

// Horizontal travel and wheel spin are the only mechanical coordinates.
// With a fixed wheel height of 0.375 m, 3 m/s and -8 rad/s give pure rolling.
inline configuration::MechanicalAssemblyInput MakeTyreTestInput() {
    configuration::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = 9.81;
    auto& block = input.blocks.emplace_back();
    auto& vehicle = block.mechanics;
    vehicle.vehicle_name = "single wheel";
    vehicle.mechanical_definition_identifier = "single_wheel";
    vehicle.rigid_bodies = {
        {.name = "carrier", .mass_kilograms = 3.0,
         .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()},
        {.name = "wheel", .mass_kilograms = 2.0,
         .inertia_moments_about_center_of_mass_kilogram_square_meters = 2.0 * Eigen::Vector3d::Ones()}};
    vehicle.fixed_frames.push_back({.name = "hub", .body_name = "world",
                                    .position_in_body_frame_meters = {0.0, 0.0, -0.375}});
    vehicle.prismatic_joints.push_back({"travel", "hub", "carrier", Eigen::Vector3d::UnitX()});
    vehicle.angle_driven_frames.push_back({.name = "steered", .parent_frame_name = "carrier",
                                           .angle_channel_name = "heading"});
    vehicle.revolute_joints.push_back({"spin", "steered", "wheel", Eigen::Vector3d::UnitY()});
    block.prismatic_joints.push_back({"travel", 0.0, 3.0});
    block.revolute_joints.push_back({"spin", 0.0, -8.0});
    vehicle.tyre_road_contacts.push_back({
        "tyre", "wheel", {.free_radius_meters = 0.5, .vertical_stiffness_newtons_per_meter = 8000,
        .vertical_damping_newton_seconds_per_meter = 0, .nominal_load_newtons = 1000,
        .nominal_friction = 1, .longitudinal_slip_stiffness_newtons = 6000,
        .lateral_slip_stiffness_newtons = 8000, .lateral_stiffness_load_slope = 0,
        .sliding_slip = 0.3, .sliding_force_newtons = 800, .asymptotic_force_newtons = 400,
        .inflation_pressure_kilopascals = 200, .nominal_width_meters = 0.2, .relaxation_length_meters = 0.75,
        .rolling_resistance_coefficient = 0, .effective_radius_coefficient = 1,
        .lateral_stiffness_newtons_per_meter = 0}, 1, 1});
    block.tyre_lateral_forces.push_back({"tyre", 100.0});
    return input;
}

}  // namespace orvd::vehicle_simulation::test
