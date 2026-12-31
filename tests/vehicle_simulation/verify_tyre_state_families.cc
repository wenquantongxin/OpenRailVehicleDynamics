#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <variant>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/assemble_vehicle_multibody_model.h"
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
        block.mechanics.force_elements.series_spring_viscous_dampers.push_back(
            {"series", "world", "anchor", "longitudinal", 10.0, 2.0});
        block.mechanics.force_elements.series_spring_viscous_dampers.push_back(
            {"second", "world", "anchor", "longitudinal", 14.0, 2.0});
        block.series_spring_viscous_dampers.push_back({"series", 5.0});
        block.series_spring_viscous_dampers.push_back({"second", -3.0});
    }
    const auto speed = block.prismatic_joints.front().linear_rate_meters_per_second;
    const auto length = block.mechanics.tyre_road_contacts.front().parameters.relaxation_length_meters;
    if (!with_tyre) {
        block.mechanics.tyre_road_contacts.clear();
        block.tyre_lateral_forces.clear();
    }

    auto assembled = configuration::AssembleMechanicalSystem(input);
    const auto& system = assembled.vehicle_system->system();
    const auto declared = configuration::DescribeIntegrationStates(block.mechanics);
    Require(declared == configuration::IntegrationStateFamilies{
                            .translation = 2, .angle = 1, .quaternion = 1,
                            .series_force = with_series_force ? 2u : 0u, .tyre_lateral_force = with_tyre} &&
                declared == configuration::DescribeIntegrationStates(system),
            "declared and assembled state families must agree for every combination of internal states");
    const int nq = system.generalized_positions_state_range().size();
    const int nv = system.generalized_velocities_state_range().size();
    const auto series = system.series_spring_damper_force_state_range();
    const auto tyres = system.tyre_lateral_force_state_range();
    const auto z = system.internal_state_range();
    const auto& layout = system.internal_state_layout();
    const int series_count = with_series_force ? 2 : 0;
    Require(nq == 9 && nv == 8 && layout.series_force.start == 0 &&
                layout.series_force.size == series_count &&
                layout.tyre_lateral_force.start == series_count &&
                layout.tyre_lateral_force.size == int(with_tyre) && layout.size() == z.size(),
            "local slices must start at the origin of z");
    Require(series.start() == nq + nv && series.size() == series_count &&
                tyres.start() == series.start() + series.size() && tyres.size() == int(with_tyre) &&
                z.start() == series.start() && z.size() == series.size() + tyres.size() &&
                system.continuous_state_size() == nq + nv + z.size(),
            "internal force families have the wrong order or size");

    configuration::OdeIntegrationParameters ode{
        configuration::OdeIntegrationMethod::kCvodeBdf5, 1e-9, 1e-11, 2e-11};
    if (with_series_force) ode.series_force_absolute_tolerance_newtons = 3e-6;
    if (with_tyre) ode.tyre_lateral_force_absolute_tolerance_newtons = 4e-5;
    const auto config = vehicle_simulation::MakeVehicleIntegrationConfiguration({ode, 1000}, system);
    const auto& absolute = std::get<integrators::CvodeBdf5Configuration>(config.method)
                               .tolerances.component_absolute_tolerances();
    Require(absolute.size() == system.continuous_state_size() &&
                (absolute.head(nq).array() == 1e-11).all() &&
                (absolute.segment(nq, nv).array() == 2e-11).all() &&
                (absolute.segment(series.start(), series.size()).array() == 3e-6).all() &&
                (absolute.segment(tyres.start(), tyres.size()).array() == 4e-5).all(),
            "the component tolerances must follow q, v, series force and tyre lateral force");

    const auto check_setting = [&](const auto& settings, bool active, const char* field) {
        try {
            (void)vehicle_simulation::MakeVehicleIntegrationConfiguration({settings, 1000}, system);
            Require(!active, "invalid scale accepted for an active state family");
        } catch (const configuration::SimulationSettingsError& error) {
            Require(active && error.field == field, "wrong field in scale refusal");
        }
    };
    for (const auto value : std::array<std::optional<double>, 3>{std::nullopt, 0.0, -1.0}) {
        auto trial = ode;
        trial.series_force_absolute_tolerance_newtons = value;
        check_setting(trial, with_series_force, "series_force_absolute_tolerance_newtons");
        trial = ode;
        trial.tyre_lateral_force_absolute_tolerance_newtons = value;
        check_setting(trial, with_tyre, "tyre_lateral_force_absolute_tolerance_newtons");
    }
    auto radau = ode;
    radau.method = configuration::OdeIntegrationMethod::kRadau5;
    radau.relative_tolerance = 2e-15;
    radau.tyre_lateral_force_absolute_tolerance_newtons = 1e308;
    check_setting(radau, with_tyre, "tyre_lateral_force_absolute_tolerance_newtons");

    auto& accepted = *assembled.initial_context;
    const auto& plan = assembled.vehicle_system->compiled_plan();
    if (with_series_force) {
        Require(plan.DescribeStateDerivative(series.start()).contains("'series' force rate") &&
                    plan.DescribeStateDerivative(series.start() + 1).contains("'second' force rate"),
                "series force rates must name the corresponding element");
    }
    if (with_tyre) {
        Require(plan.DescribeStateDerivative(tyres.start()) == "tyre 'tyre' lateral force rate",
                "tyre derivative must use the tyre index after any series forces");
    }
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
            Require(forces[1] == -3.0 && derivative[series.start() + 1] == 21.0,
                    "second series force or derivative is in the wrong slot");
        }
        if (with_tyre) {
            const double rate = -std::abs(speed) * fy / length;
            Require(lateral[0] == fy && std::abs(derivative[tyres.start()] - rate) <= 1e-8 * std::abs(rate),
                    "tyre state or derivative is in the wrong slot");
        }
    };
    check(*trial, 7.0, -13.0);
    check(accepted, 5.0, 100.0);

    const configuration::CoordinateNewtonParameters mechanical{1e-10, 1e-10, 1e-9, 1};
    configuration::NewmarkIntegrationParameters newmark{
        1'000'000, {12, mechanical, mechanical, mechanical}};
    if (with_series_force) {
        check_setting(newmark, true, "newton.scales.series_force.correction");
        newmark.newton.series_force = {1e-9, 2e-9, 10};
    }
    if (with_tyre) {
        check_setting(newmark, true, "newton.scales.tyre_lateral_force.correction");
        newmark.newton.tyre_lateral_force.correction = 3e-9;
        check_setting(newmark, true, "newton.scales.tyre_lateral_force.residual");
        newmark.newton.tyre_lateral_force = {3e-9, 4e-9, 30000};
    }
    const auto resolved = vehicle_simulation::MakeVehicleIntegrationConfiguration({newmark, 1000}, system);
    const auto& solver = std::get<integrators::NewmarkConfiguration>(resolved.method).nonlinear_solver;
    const auto check_scales = [&](const Eigen::VectorXd& values, double force, double tyre) {
        Require(values.size() == z.size() &&
                    (values.head(series_count).array() == force).all() &&
                    (values.tail(tyres.size()).array() == tyre).all(),
                "internal Newton scales must follow the two state families");
    };
    check_scales(solver.internal_state_correction_scales, 1e-9, 3e-9);
    check_scales(solver.internal_state_residual_scales, 2e-9, 4e-9);
    check_scales(solver.internal_state_reference_scales, 10, 30000);

    // Fixed endpoints and pure rolling give three independent exponential decays.
    constexpr double end = 0.1;
    Eigen::VectorXd exact(z.size());
    if (with_series_force) exact.head<2>() << 5 * std::exp(-5 * end), -3 * std::exp(-7 * end);
    if (with_tyre) exact[series_count] = 100 * std::exp(-speed * end / length);
    system.CopyContinuousState(accepted, state);
    for (bool implicit : {true, false}) {
        Eigen::ArrayXd previous;
        for (std::uint64_t steps : {100, 200, 400}) {
            newmark.step_size_nanoseconds = 100'000'000 / steps;
            configuration::IntegrationParameters parameters{newmark, 1000};
            if (!implicit) parameters.method = configuration::ZhaiIntegrationParameters{newmark.step_size_nanoseconds};
            const auto integrate = [&](std::span<const double> times) {
                auto context = system.CreateDefaultRuntimeContext(0.0);
                system.SetContinuousState(*context, state);
                vehicle_simulation::VehicleIntegration run(
                    vehicle_simulation::MakeVehicleIntegrationConfiguration(parameters, system),
                    *assembled.vehicle_system, *context, end, [](const auto&) {});
                const auto samples = run.Advance(end, times);
                Eigen::VectorXd result(state.size());
                system.CopyContinuousState(*context, result);
                Require(samples.col(0) == state && samples.col(samples.cols() - 1) == result &&
                            run.ledger().total_statistics().successful_internal_step_count == steps,
                        "dense endpoints and accepted steps must follow the requested grid");
                return result;
            };
            const auto result = integrate(std::array{0.0, end});
            if (steps == 100)
                Require(integrate(std::array{0.0, 0.0005, 0.06525, end}) == result,
                        "interior samples must not alter the trajectory");
            const auto error = (result.tail(z.size()) - exact).array().abs();
            Require((error < 1e-3).all(), "incorrect relaxation trajectory");
            if (previous.size()) {
                const auto ratio = previous / error;
                Require((ratio > 3.8 && ratio < 4.2).all(), "relaxation must converge at second order");
            }
            previous = error;
        }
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
