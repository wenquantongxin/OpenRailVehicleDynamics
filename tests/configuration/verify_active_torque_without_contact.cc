#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>

#include <Eigen/Core>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace {

void Require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void CheckTorqueWithoutContact() {
    constexpr double inertia_kg_m2 = 2.0;
    orvd::configuration::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = 9.81;
    auto& block = input.blocks.emplace_back();
    auto& mechanics = block.mechanics;
    mechanics.vehicle_name = "rotor";
    mechanics.mechanical_definition_identifier = "rotor_mechanics";
    for (const char* name : {"axis_provider", "rotor", "support"}) {
        mechanics.rigid_bodies.push_back(
            {.name = name, .mass_kilograms = 1.0,
             .inertia_moments_about_center_of_mass_kilogram_square_meters =
                 Eigen::Vector3d::Constant(inertia_kg_m2)});
    }
    mechanics.weld_joints = {{"fixed_axis", "world", "axis_provider"},
                             {"fixed_support", "world", "support"}};
    mechanics.revolute_joints.push_back({"spin", "world", "rotor", Eigen::Vector3d::UnitY(), 0.0});
    block.revolute_joints.push_back({"spin", 0.0, 0.0});
    mechanics.active_torque_couples.push_back({"drive", "axis_provider", "rotor", "support"});

    const auto declaration = orvd::configuration::AssembleMechanicalDeclaration(input);
    Require(declaration->system().held_active_torque_count() == 1 &&
                declaration->active_torque_plan()->channel_name(0) == "drive",
            "declaration assembly lost the recorded torque channel");
    const auto scenario = orvd::configuration::AssembleMechanicalSystem(input);
    const auto& assembled = *scenario.vehicle_system;
    const auto& system = assembled.system();
    auto& context = *scenario.initial_context;
    Require(system.held_active_torque_count() == 1 && system.active_torque_body_wrench_count() == 2,
            "one torque channel must have one held input and two wrench slots");
    Require(!system.wheel_rail_contact_force_plan() && system.wheel_rail_body_wrench_count() == 0 &&
                context.wheel_rail_projection_station_hints_meters().empty(),
            "torque alone must not allocate wheel-rail slots or projection hints");
    Require(system.vehicle_body_wrench_count() == 0 &&
                system.series_spring_damper_force_state_range().size() == 0,
            "torque alone must not allocate mechanical force slots or internal states");

    const auto& model = assembled.model();
    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
    const auto driven = model.GetRigidBodyByName("rotor");
    const auto reaction = model.GetRigidBodyByName("support");
    const auto spin = model.GetJointVelocityRange(model.GetJointByName("spin"));
    const int velocity_index = system.generalized_velocities_state_range().start() + spin.start();
    Eigen::VectorXd derivative(system.continuous_state_size());
    for (double torque : {0.0, 6.0, -6.0}) {
        const std::array torques{torque};
        system.SetHeldInputs(context, {.torques_newton_metres = torques});
        std::array<orvd::multibody_model::AppliedBodyWrench, 2> wrenches;
        assembled.active_torque_plan()->CalcAppliedForces(component.context(), torques, wrenches);
        Require(wrenches[0].body == driven && wrenches[1].body == reaction,
                "only the driven and reaction bodies must receive wrenches");
        const Eigen::Vector3d moment = torque * Eigen::Vector3d::UnitY();
        Require(wrenches[0].expressed_in_frame == model.world_frame() &&
                    wrenches[1].expressed_in_frame == model.world_frame() &&
                    (wrenches[0].torque_about_point_newton_metres - moment).norm() <= 1e-8 &&
                    (wrenches[1].torque_about_point_newton_metres + moment).norm() <= 1e-8,
                "the driven and reaction bodies must receive opposite moments about the provider axis");

        assembled.compiled_plan().CalcStateTimeDerivatives(context, derivative);
        const double expected = torque / inertia_kg_m2;
        constexpr double zero_acceleration_tolerance_rad_s2 = 1e-12;
        const double tolerance = expected == 0.0 ? zero_acceleration_tolerance_rad_s2
                                                 : 1e-8 * std::abs(expected);
        Require(std::abs(derivative[velocity_index] - expected) <= tolerance,
                "angular acceleration of the driven body must equal torque divided by Iyy");
    }
}

}  // namespace

int main() {
    try {
        CheckTorqueWithoutContact();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
