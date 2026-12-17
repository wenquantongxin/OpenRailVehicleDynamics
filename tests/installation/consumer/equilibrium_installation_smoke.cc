// Hold a block by a spring through the installed equilibrium library alone: once
// by the spring's preload, once by its deformation.

#include <cmath>
#include <variant>

#include "orvd/equilibrium/solve_preload.h"
#include "orvd/equilibrium/solve_static_equilibrium.h"

int main() {
    orvd::configuration::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = 9.81;
    auto& block = input.blocks.emplace_back();
    block.mechanics.vehicle_name = "block";
    block.mechanics.mechanical_definition_identifier = "block";
    block.mechanics.rigid_bodies.push_back(
        {.name = "block",
         .moves_freely_in_world = true,
         .mass_kilograms = 2.0,
         .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()});
    block.mechanics.translational_spring_dampers.push_back(
        {.name = "spring",
         .reference_frame_name = "block",
         .opposite_frame_name = "world",
         .stiffness_newtons_per_meter = {0.0, 0.0, 1e4}});
    block.free_bodies.push_back(orvd::configuration::WorldBodyInitialState{
        {"block"}, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});

    const auto solution = orvd::equilibrium::SolvePreload(input);
    const double lift =
        -solution.nominal_forces.at(0).force_on_reference_end_in_reference_frame_newtons.z();
    const auto& left_over = solution.remaining_accelerations.at(0);
    if (left_over.of_mass_center_in_world_meters_per_second_squared.norm() > 1e-9 ||
        std::abs(lift - 2.0 * 9.81) > 1e-9)
        return 1;

    block.translational_spring_dampers.push_back({"spring", Eigen::Vector3d::Zero()});
    const auto settled = orvd::equilibrium::SolveStaticEquilibrium(input);
    const auto& body = std::get<orvd::configuration::WorldBodyInitialState>(
        settled.blocks.at(0).free_bodies.at(0));
    return std::abs(body.world_pose.position_meters.z() - 2.0 * 9.81 / 1e4) < 1e-12 ? 0 : 1;
}
