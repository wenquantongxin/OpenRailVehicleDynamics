// The generalized-force balance of the three library vehicles, away from
// equilibrium and for accelerations they would not take by themselves.
//
// Each source is projected once more with point Jacobians, and the residual is
// compared with M (a - vdot), where vdot comes from forward dynamics. No internal
// state changes once each is where it settles.

#include <algorithm>
#include <array>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <span>
#include <vector>

#include <Eigen/Dense>

#include "configuration/standard_gauge_fixture.h"
#include "installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

namespace cfg = orvd::configuration;
using cfg::AssembledMechanicalSystem;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using orvd::multibody_model::AppliedBodyWrench;

int failure_count = 0;

void Expect(bool condition, const char* vehicle, const char* description) {
    if (!condition) {
        std::printf("FAIL %s: %s\n", vehicle, description);
        ++failure_count;
    }
}

struct SourceWrenches {
    std::vector<AppliedBodyWrench> vehicle, wheel_rail, active_torque, tyre_road;
};

SourceWrenches EvaluateSources(const AssembledMechanicalSystem& scene) {
    const auto& assembled = *scene.vehicle_system;
    auto& context = *scene.initial_context;
    const auto& system = assembled.system();
    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
    const auto& layout = system.body_wrench_layout();
    const auto& states = system.internal_state_layout();
    SourceWrenches wrenches;
    VectorXd series_rates(states.series_force.size), tyre_rates(states.tyre_lateral_force.size);
    wrenches.vehicle.resize(layout.vehicle.size);
    assembled.force_plan().CalcAppliedForces(
        context.time_seconds(), component.context(), context.series_spring_damper_forces(),
        context.nominal_forces(), wrenches.vehicle, series_rates);
    if (const auto* contact = assembled.wheel_rail_contact_force_plan()) {
        wrenches.wheel_rail.resize(layout.wheel_rail.size);
        contact->CalcAppliedForces(component.context(), *contact->CreateWorkspace(),
                                   context.wheel_rail_projection_station_hints_meters(),
                                   context.nominal_rail_offsets_meters(),
                                   wrenches.wheel_rail);
    }
    if (const auto* drive = assembled.active_torque_plan()) {
        const auto& torques = context.held_inputs().torques_newton_metres;
        wrenches.active_torque.resize(layout.active_torque.size);
        drive->CalcAppliedForces(component.context(),
                                 {torques.data(), static_cast<std::size_t>(torques.size())},
                                 wrenches.active_torque);
    }
    if (const auto* tyres = assembled.tyre_road_contact_force_plan()) {
        wrenches.tyre_road.resize(layout.tyre_road.size);
        tyres->CalcAppliedForces(component.context(), context.tyre_lateral_forces(),
                                 wrenches.tyre_road, tyre_rates);
    }
    return wrenches;
}

void Disturb(const AssembledMechanicalSystem& scene) {
    const auto& system = scene.vehicle_system->system();
    auto& context = *scene.initial_context;
    VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(context, state);
    for (const auto& block : system.multibody_model().coordinate_blocks())
        if (block.kind != orvd::multibody_model::MechanicalCoordinateKind::kFreeQuaternion)
            state.segment(block.positions.start(), block.positions.size()).array() += 1e-4;
    const auto rates = system.generalized_velocities_state_range();
    const auto internal = system.internal_state_range();
    for (int i = 0; i < rates.size(); ++i)
        state[rates.start() + i] += (i % 2 ? 0.01 : -0.01) * (1 + i % 3);
    for (int i = 0; i < internal.size(); ++i)
        state[internal.start() + i] += 50.0 * (i + 1);
    system.SetContinuousState(context, state);
    const auto& held = context.held_inputs();
    const VectorXd angles = VectorXd::LinSpaced(held.angles_radians.size(), -0.02, 0.03);
    const VectorXd torques = VectorXd::LinSpaced(held.torques_newton_metres.size(), -400.0, 900.0);
    system.SetHeldInputs(
        context,
        {.angles_radians = std::span(angles.data(), static_cast<std::size_t>(angles.size())),
         .torques_newton_metres =
             std::span(torques.data(), static_cast<std::size_t>(torques.size()))});
}

void CheckBalance(const char* vehicle, const AssembledMechanicalSystem& scene) {
    Disturb(scene);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& plan = assembled.compiled_plan();
    const auto& model = assembled.model();
    auto& context = *scene.initial_context;
    const int nq = model.num_generalized_positions();
    const int nv = model.num_generalized_velocities();
    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());

    VectorXd state_before(system.continuous_state_size());
    system.CopyContinuousState(context, state_before);
    const VectorXd nominal_before = context.nominal_forces();
    const auto held_before = context.held_inputs();
    const auto hints = context.wheel_rail_projection_station_hints_meters();
    const std::vector<double> hints_before(hints.begin(), hints.end());

    VectorXd accelerations(nv);
    for (int i = 0; i < nv; ++i) accelerations[i] = (i % 2 ? -0.1 : 0.1) * (1 + i % 4);
    const auto balance = plan.CalcGeneralizedForceBalance(context, accelerations);

    VectorXd state_after(state_before.size());
    system.CopyContinuousState(context, state_after);
    Expect(state_after == state_before && context.nominal_forces() == nominal_before &&
               context.held_inputs().angles_radians == held_before.angles_radians &&
               context.held_inputs().torques_newton_metres == held_before.torques_newton_metres &&
               std::ranges::equal(hints, hints_before),
           vehicle, "the balance writes no state, nominal force, held input or projection hint");

    VectorXd derivatives(system.continuous_state_size());
    plan.CalcStateTimeDerivatives(context, derivatives);
    const VectorXd vdot = derivatives.segment(nq, nv);
    MatrixXd mass(nv, nv);
    model.CalcGeneralizedMassMatrix(component.context(), mass);
    VectorXd gravity(nv), bias(nv);
    model.CalcGravityAppliedGeneralizedForces(component.context(), gravity);
    model.CalcVelocityBiasGeneralizedForces(component.context(), bias);

    // Every quantity that cancels in the comparison, wrench by wrench: within
    // one source the wrenches may already cancel each other.
    VectorXd scale = gravity.cwiseAbs() + bias.cwiseAbs() +
                     mass.cwiseAbs() * (accelerations.cwiseAbs() + vdot.cwiseAbs());
    const auto project = [&](std::span<const AppliedBodyWrench> wrenches) {
        VectorXd total = VectorXd::Zero(nv);
        MatrixXd angular(3, nv), translational(3, nv);
        for (const AppliedBodyWrench& wrench : wrenches) {
            model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                component.context(), wrench.body, wrench.point_position_in_body_frame_meters,
                &angular, &translational);
            const Eigen::Matrix3d axes =
                model.CalcPoseInWorld(component.context(), wrench.expressed_in_frame).rotation();
            const VectorXd generalized =
                angular.transpose() * (axes * wrench.torque_about_point_newton_metres) +
                translational.transpose() * (axes * wrench.force_newtons);
            total += generalized;
            scale += generalized.cwiseAbs();
        }
        return total;
    };
    const auto wrenches = EvaluateSources(scene);
    const std::array projected{project(wrenches.vehicle), project(wrenches.wheel_rail),
                               project(wrenches.active_torque), project(wrenches.tyre_road)};
    const std::array reported{&balance.vehicle, &balance.wheel_rail, &balance.active_torque,
                              &balance.tyre_road};
    const std::array present{true, !wrenches.wheel_rail.empty(), !wrenches.active_torque.empty(),
                             !wrenches.tyre_road.empty()};

    // Point Jacobians take their lever arms from world positions some 10 m from
    // the origin. Their rounding of 1e-15 m, under spring forces of 60 kN, is
    // far above that of the tree's own sweeps.
    constexpr double kPointJacobianTolerance = 1e-12;
    constexpr double kTreeTolerance = 64.0 * std::numeric_limits<double>::epsilon();
    const auto largest_relative = [&](const VectorXd& difference) {
        return (difference.array().abs() / scale.array()).maxCoeff();
    };
    for (std::size_t source = 0; source < projected.size(); ++source) {
        Expect(largest_relative(*reported[source] - projected[source]) <= kPointJacobianTolerance,
               vehicle, "a source's generalized force agrees with point Jacobians");
        Expect(reported[source]->isZero(0.0) != present[source], vehicle,
               "exactly the sources the vehicle has contribute");
    }
    const VectorXd residual = balance.Residual();
    const double mismatch = largest_relative(residual - mass * (accelerations - vdot));
    Expect(mismatch <= kTreeTolerance, vehicle,
           "the residual agrees with the accelerations of forward dynamics");
    const double largest_residual = residual.cwiseAbs().maxCoeff();
    Expect(largest_residual > 1e3, vehicle, "the compared state is clearly out of balance");

    const int internal = system.internal_state_range().size();
    const double disturbed = derivatives.tail(internal).lpNorm<Eigen::Infinity>();
    state_after.tail(internal) = plan.CalcSteadyInternalStates(context);
    system.SetContinuousState(context, state_after);
    plan.CalcStateTimeDerivatives(context, derivatives);
    Expect(derivatives.tail(internal).lpNorm<Eigen::Infinity>() < 1e-12 * disturbed, vehicle,
           "the internal states settle where they no longer change");
    std::printf("%s: largest residual %.3e, mismatch with forward dynamics %.1e of what cancels\n",
                vehicle, largest_residual, mismatch);
}

AssembledMechanicalSystem AssembleRailVehicle(const std::filesystem::path& root,
                                              const char* vehicle) {
    const auto directory = root / "vehicle_library" / vehicle;
    return cfg::AssembleMechanicalSystem(orvd::test::ContactAssemblyInput(
        cfg::LoadVehicleDefinitionFromJsonFile(directory / "vehicle_definition.json"),
        cfg::LoadResolvedStartupStateFromJsonFile(directory /
                                                  "startup_states/moving_startup_60kmh.json"),
        orvd::test::ReferenceContact(root, vehicle),
        {cfg::LoadTrackGeometryRecordFromJsonFile(
             root / "track_library/geometries/straight_level_2000m.json"),
         orvd::test::LoadStandardGaugeCrossSection(root), nullptr}));
}

AssembledMechanicalSystem AssembleVtt(const std::filesystem::path& root) {
    const auto document =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    return cfg::AssembleMechanicalSystem(
        orvd::vehicle_project::ResolveProjectAssemblyInput(document.model, 9.81, {}, {}));
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_vehicle_generalized_force_balance DATA_ROOT\n");
        return 2;
    }
    const std::filesystem::path root = argv[1];
    CheckBalance("gz18", AssembleRailVehicle(root, "gz18"));
    CheckBalance("irw", AssembleRailVehicle(root, "irw"));
    CheckBalance("vtt", AssembleVtt(root));
    return failure_count == 0 ? 0 : 1;
}
