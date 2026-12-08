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
    if (with_series_force) {
        block.mechanics.fixed_frames.push_back({"anchor", "world", Eigen::Vector3d::UnitX()});
        block.mechanics.series_spring_viscous_dampers.push_back(
            {"series", "world", "anchor", "longitudinal", 8.0, 2.0});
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
    Require(series.start() == nq + nv && series.size() == int(with_series_force) &&
                tyres.start() == series.start() + series.size() && tyres.size() == int(with_tyre) &&
                z.start() == series.start() && z.size() == series.size() + tyres.size() &&
                system.continuous_state_size() == nq + nv + z.size(),
            "internal force families have the wrong order or size");

    const configuration::OdeIntegrationParameters ode{
        configuration::OdeIntegrationMethod::kCvodeBdf5, 1e-9, 1e-11, 2e-11, 3e-6, 4e-5};
    const auto config = vehicle_simulation::MakeVehicleIntegrationConfiguration({ode, 1000}, system);
    const auto& absolute = std::get<integrators::CvodeBdf5Configuration>(config.method)
                               .tolerances.component_absolute_tolerances();
    Require(absolute.size() == system.continuous_state_size() &&
                (absolute.head(nq).array() == 1e-11).all() &&
                (absolute.segment(nq, nv).array() == 2e-11).all() &&
                (absolute.segment(series.start(), series.size()).array() == 3e-6).all() &&
                (absolute.segment(tyres.start(), tyres.size()).array() == 4e-5).all(),
            "the component tolerances must follow q, v, series force and tyre lateral force");

    if (!with_series_force || !with_tyre) return;
    auto& accepted = *assembled.initial_context;
    const auto& plan = assembled.vehicle_system->compiled_plan();
    auto trial = system.CreateDefaultRuntimeContext(0.0);
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(accepted, state);
    state[series.start()] = 7.0;
    state[tyres.start()] = -13.0;
    system.SetContinuousState(*trial, state);
    Eigen::VectorXd derivative(state.size());
    const auto check = [&](system_assembly::SystemRuntimeContext& context, double series_force, double fy) {
        plan.CalcStateTimeDerivatives(context, derivative);
        const double tyre_rate = -std::abs(speed) * fy / length;
        Require(context.series_spring_damper_forces()[0] == series_force &&
                    context.tyre_lateral_forces()[0] == fy &&
                    std::abs(derivative[series.start()] + 4.0 * series_force) <= 1e-8 * std::abs(4.0 * series_force) &&
                    std::abs(derivative[tyres.start()] - tyre_rate) <= 1e-8 * std::abs(tyre_rate),
                "each force plan must use its own state and derivative in this context");
    };
    check(*trial, 7.0, -13.0);
    check(accepted, 5.0, 100.0);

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
        VerifyFamilies(true, false);
        VerifyFamilies(false, true);
        VerifyFamilies(true, true);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
