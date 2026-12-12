#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <variant>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"
#include "tyre_test_system.h"

namespace {
using namespace orvd;

void Require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void VerifyFamilies(bool with_series_force, bool with_tyre) {
    auto input = vehicle_simulation::test::MakeTyreTestInput();
    auto& block = input.blocks.front();
    // A free body's quaternion makes nq and nv different without changing the rolling wheel.
    block.mechanics.rigid_bodies.push_back({
        .name = "free", .moves_freely_in_world = true, .mass_kilograms = 1.0,
        .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()});
    block.free_bodies.emplace_back(configuration::WorldBodyInitialState{
        {"free"}, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()});
    if (with_series_force) {
        block.mechanics.fixed_frames.push_back({"anchor", "world", Eigen::Vector3d::UnitX()});
        block.mechanics.series_spring_viscous_dampers.push_back(
            {"series", "world", "anchor", "longitudinal", 10.0, 2.0});
        block.series_spring_viscous_dampers.push_back({"series", 5.0});
    }
    const auto speed = block.prismatic_joints.front().linear_rate_meters_per_second;
    const auto length = block.mechanics.tyre_road_contacts.front().parameters.relaxation_length_meters;
    if (!with_tyre) {
        block.mechanics.tyre_road_contacts.clear();
        block.tyre_lateral_forces.clear();
    }

    auto assembled = configuration::AssembleMechanicalSystem(input);
    const auto& system = assembled.vehicle_system->system();
    const int nq = system.generalized_positions_state_range().size();
    const int nv = system.generalized_velocities_state_range().size();
    const auto series = system.series_spring_damper_force_state_range();
    const auto tyres = system.tyre_lateral_force_state_range();
    const auto z = system.internal_state_range();
    const auto& layout = system.internal_state_layout();
    Require(nq == 9 && nv == 8 && layout.series_force.start == 0 &&
                layout.series_force.size == int(with_series_force) &&
                layout.tyre_lateral_force.start == int(with_series_force) &&
                layout.tyre_lateral_force.size == int(with_tyre) && layout.size() == z.size(),
            "local slices must start at the origin of z");
    Require(series.start() == nq + nv && series.size() == int(with_series_force) &&
                tyres.start() == series.start() + series.size() && tyres.size() == int(with_tyre) &&
                z.start() == series.start() && z.size() == series.size() + tyres.size() &&
                system.continuous_state_size() == nq + nv + z.size(),
            "internal force families have the wrong order or size");

    const configuration::OdeIntegrationParameters ode{
        configuration::OdeIntegrationMethod::kCvodeBdf5, 1e-9, 1e-11, 2e-11,
        with_series_force ? 3e-6 : 0.0, with_tyre ? 4e-5 : 0.0};
    configuration::RequireValidIntegrationParameters({ode, 1000}, with_series_force, with_tyre);
    const auto config = vehicle_simulation::MakeVehicleIntegrationConfiguration({ode, 1000}, system);
    const auto& absolute = std::get<integrators::CvodeBdf5Configuration>(config.method)
                               .tolerances.component_absolute_tolerances();
    Require(absolute.size() == system.continuous_state_size() &&
                (absolute.head(nq).array() == 1e-11).all() &&
                (absolute.segment(nq, nv).array() == 2e-11).all() &&
                (absolute.segment(series.start(), series.size()).array() == 3e-6).all() &&
                (absolute.segment(tyres.start(), tyres.size()).array() == 4e-5).all(),
            "the component tolerances must follow q, v, series force and tyre lateral force");

    auto& accepted = *assembled.initial_context;
    const auto& plan = assembled.vehicle_system->compiled_plan();
    auto trial = system.CreateDefaultRuntimeContext(0.0);
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(accepted, state);
    if (with_series_force) state[series.start()] = 7.0;
    if (with_tyre) state[tyres.start()] = -13.0;
    system.SetContinuousState(*trial, state);
    Eigen::VectorXd derivative(state.size());
    const auto check = [&](system_assembly::SystemRuntimeContext& context, double series_force, double fy) {
        plan.CalcStateTimeDerivatives(context, derivative);
        const auto forces = context.series_spring_damper_forces();
        const auto lateral = context.tyre_lateral_forces();
        Require(forces.size() == series.size() && lateral.size() == tyres.size() && derivative.allFinite(),
                "state views and derivatives must cover the active blocks");
        if (with_series_force) {
            const double rate = -5.0 * series_force;
            Require(forces[0] == series_force && std::abs(derivative[series.start()] - rate) <= 1e-8 * std::abs(rate),
                    "series force or derivative is in the wrong slot");
        }
        if (with_tyre) {
            const double rate = -std::abs(speed) * fy / length;
            Require(lateral[0] == fy && std::abs(derivative[tyres.start()] - rate) <= 1e-8 * std::abs(rate),
                    "tyre state or derivative is in the wrong slot");
        }
    };
    check(*trial, 7.0, -13.0);
    check(accepted, 5.0, 100.0);

    if (!with_tyre) return;
    auto radau = ode;
    radau.method = configuration::OdeIntegrationMethod::kRadau5;
    radau.relative_tolerance = 2e-15;
    radau.tyre_lateral_force_absolute_tolerance_newtons = 1e308;
    try {
        configuration::RequireValidIntegrationParameters({radau, 1000}, with_series_force, true);
        throw std::runtime_error("Radau5 accepted an overflowing transformed tolerance");
    } catch (const configuration::SimulationSettingsError& error) {
        Require(error.field == "tyre_lateral_force_absolute_tolerance_newtons",
                "the tolerance error must identify the tyre field with or without series forces");
    }

    const std::array<integrators::SystemIntegrationMethodConfiguration, 2> methods{
        integrators::NewmarkConfiguration{1e-3, {}}, integrators::ZhaiConfiguration{1e-3}};
    for (const auto& method : methods) {
        const auto name = std::holds_alternative<integrators::NewmarkConfiguration>(method) ? "newmark" : "zhai";
        try {
            integrators::SystemContinuousStateAdvancer advancer(
                system, plan, accepted, integrators::SystemIntegrationConfiguration{method},
                integrators::NoCallTimeAppliedForces{});
        } catch (const std::invalid_argument& error) {
            Require(error.what() == std::string(name) + " does not support tyre lateral force states",
                    "the refusal must identify the integration method and tyre lateral force family");
            continue;
        }
        throw std::runtime_error(std::string(name) + " accepted tyre lateral force states");
    }
}
}  // namespace

int main() {
    try {
        VerifyFamilies(false, false);
        VerifyFamilies(true, false);
        VerifyFamilies(false, true);
        VerifyFamilies(true, true);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
