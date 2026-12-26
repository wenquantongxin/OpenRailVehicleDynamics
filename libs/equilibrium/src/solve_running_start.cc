#include "orvd/equilibrium/solve_running_start.h"

#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <stdexcept>
#include <utility>

#include "orvd/equilibrium/solution_not_found.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "rolling_motion.h"
#include "vehicle_at_rest.h"
#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using Eigen::MatrixXd;
using Eigen::VectorXd;
using internal::RollingMotion;
using internal::VehicleAtRest;
using multibody_model::MechanicalCoordinateKind;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;

// Of the total weight, with moments taken over 1 m.
constexpr double kBalanceTolerance = 1e-8;

double Largest(const VectorXd& values) { return values.lpNorm<Eigen::Infinity>(); }

struct SteadyState {
    VectorXd positions;
    VectorXd speeds;  // of the rolling motion's modes
    double relative_speed_change_per_second{};
    VectorXd missing_force{};  // the generalized force still missing
};

// A vehicle in states of one rolling motion. Steps are small and given in
// generalized velocity coordinates: in m, or in rad.
class RollingVehicle {
  public:
    RollingVehicle(VehicleAtRest& vehicle, const RollingMotion& motion)
        : vehicle_(vehicle),
          motion_(motion),
          initial_other_velocities_(motion.other_velocities),
          model_(vehicle.assembled->model()),
          shares_(motion.modes.completeOrthogonalDecomposition().pseudoInverse()) {}

    [[nodiscard]] SteadyState StatedState() {
        return Evaluate({.positions = vehicle_.context->generalized_positions(),
                         .speeds = motion_.speeds});
    }

    [[nodiscard]] SteadyState Moved(const SteadyState& from, VectorXd step) {
        SteadyState next = from;
        // What a step has of the rolling motion's modes changes the common acceleration, by
        // g for 1 m, and the speeds that are not given. The rest changes the pose.
        const VectorXd own = internal::IntoOwnAxes(model_, from.positions, std::move(step));
        const VectorXd share = shares_ * own;
        step = internal::IntoWorldAxes(model_, from.positions, own - motion_.modes * share);
        next.relative_speed_change_per_second +=
            share[0] * vehicle_.input.gravitational_acceleration_meters_per_second_squared /
            motion_.speed_meters_per_second;
        next.speeds += share.cwiseProduct(motion_.speed_steps);
        VectorXd change(from.positions.size());
        model_.MapGeneralizedVelocitiesToPositionDerivatives(Install(from), step, &change);
        next.positions += change;
        for (const auto& block : model_.coordinate_blocks())
            if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
                next.positions.segment<4>(block.positions.start()).normalize();
        const auto& system = vehicle_.assembled->system();
        if (const auto* constraints = system.constraints()) {
            const auto view =
                system.GetMultibodyComponentView(*vehicle_.context, system.multibody_component());
            model_.SetGeneralizedPositions(&view.context(), next.positions);
            constraints->ClosePositions(view.context(), *view.constraint_workspace());
            next.positions = view.context().generalized_positions();
        }
        return Evaluate(std::move(next));
    }

    // The state in the motion that belongs to its pose. At which rate a joint keeps what
    // hangs on a wheel from turning may depend on the angles of the joints in between.
    [[nodiscard]] SteadyState InMotionOfItsPose(SteadyState state) {
        Install(state);
        auto current = internal::CalcRollingMotion(vehicle_, motion_.speed_meters_per_second,
                                                   &initial_other_velocities_);
        motion_.modes = std::move(current.modes);
        motion_.other_velocities = std::move(current.other_velocities);
        if (motion_.modes.cols() != state.speeds.size())
            throw SolutionNotFound("the number of independent wheel speeds changed as the "
                                   "vehicle settled");
        shares_ = motion_.modes.completeOrthogonalDecomposition().pseudoInverse();
        return Evaluate(std::move(state));
    }

    // How the missing force changes with a step, by forward differences.
    [[nodiscard]] MatrixXd Stiffness(const SteadyState& state) {
        constexpr double kStep = 1e-7;
        const auto size = state.missing_force.size();
        MatrixXd stiffness(size, size);
        for (Eigen::Index column = 0; column < size; ++column)
            stiffness.col(column) =
                (Moved(state, kStep * VectorXd::Unit(size, column)).missing_force -
                 state.missing_force) /
                kStep;
        return stiffness;
    }

    // Puts the vehicle into the state, with the internal forces that its elements settle at.
    const MultibodyEvaluationContext& Install(const SteadyState& state) {
        velocities_ =
            internal::IntoWorldAxes(model_, state.positions, motion_.modes * state.speeds);
        const auto& system = vehicle_.assembled->system();
        VectorXd values = VectorXd::Zero(system.continuous_state_size());
        values.head(state.positions.size()) = state.positions;
        values.segment(state.positions.size(), velocities_.size()) =
            velocities_ +
            internal::IntoWorldAxes(model_, state.positions, motion_.other_velocities);
        system.SetContinuousState(*vehicle_.context, values);
        values.tail(system.internal_state_range().size()) =
            vehicle_.assembled->compiled_plan().CalcSteadyInternalStates(*vehicle_.context);
        system.SetContinuousState(*vehicle_.context, values);
        return system.GetMultibodyComponentView(*vehicle_.context, system.multibody_component())
            .context();
    }

  private:
    [[nodiscard]] SteadyState Evaluate(SteadyState state) {
        Install(state);
        const VectorXd accelerations =
            state.relative_speed_change_per_second * velocities_ +
            internal::CalcTurningAccelerations(vehicle_, state.speeds, velocities_);
        state.missing_force = vehicle_.assembled->compiled_plan()
                                  .CalcGeneralizedForceBalance(*vehicle_.context, accelerations)
                                  .Residual();
        return state;
    }

    VehicleAtRest& vehicle_;
    RollingMotion motion_;
    const VectorXd initial_other_velocities_;
    const MultibodyModel& model_;
    MatrixXd shares_;      // of the rolling motion's modes in a step
    VectorXd velocities_;  // in the rolling motion's modes
};

void RequireBalance(const VehicleAtRest& vehicle, const SteadyState& state) {
    if (Largest(state.missing_force) <= kBalanceTolerance * vehicle.total_weight) return;
    const auto& model = vehicle.assembled->model();
    Eigen::Index worst;
    state.missing_force.cwiseAbs().maxCoeff(&worst);
    const auto owner = std::ranges::find_if(model.coordinate_blocks(), [&](const auto& block) {
        return block.velocities.start() <= worst &&
               worst < block.velocities.start() + block.velocities.size();
    });
    const bool translation = CoordinateFamilyOf(owner->kind) ==
                             multibody_model::MechanicalCoordinateFamily::kTranslation;
    throw SolutionNotFound(std::format(
        "the vehicle does not settle; in the last state the generalized force residual of "
        "'{}' is {:.3g} {} {}",
        configuration::CoordinateOwnerAddress(vehicle.input, model, *owner),
        state.missing_force[worst], translation ? "N along" : "N m about",
        owner->velocities.size() == 1 ? "its axis"
                                      : std::array{"x", "y", "z"}[static_cast<std::size_t>(
                                            worst - owner->velocities.start())]));
}

// Lets the vehicle sink to its place, as in a viscous medium. A step p solves
//
//     hold p + r(q + p) = 0,   r: the missing force,
//
// to first order. The springs `hold` tie every coordinate to where it is. Stiff
// ones make the step short; soft ones make it Newton's.
SteadyState Settle(RollingVehicle& system, double total_weight) {
    // Limit each component of a trial step to 0.02 m or 0.02 rad.
    constexpr double kLongestStep = 0.02;
    // Over a step this short a force changes only little, unless it jumps.
    constexpr double kShortStep = 1e-6;
    constexpr int kMostTrials = 1000;
    const double softest = 1e-4 * total_weight;

    SteadyState state = system.StatedState();
    double hold = softest;
    std::optional<MatrixXd> stiffness;
    for (int trial = 0; trial < kMostTrials && Largest(state.missing_force) > 0.0; ++trial) {
        if (!stiffness) stiffness = system.Stiffness(state);
        MatrixXd held = *stiffness;
        held.diagonal().array() += hold;
        const VectorXd step = held.partialPivLu().solve(-state.missing_force);

        // Take a step only if it runs against the missing force and if, along it,
        // no more is left of its equation than there was at the start. A step no
        // longer than kShortStep is taken also when the vehicle is driven on along
        // it, however hard.
        const double drive = -state.missing_force.dot(step);
        std::optional<SteadyState> next;
        if (drive > 0.0 && Largest(step) <= kLongestStep) {
            next = system.Moved(state, step);
            const double left = (next->missing_force + hold * step).dot(step);
            const bool across_a_jump = left < 0.0 && Largest(step) <= kShortStep;
            if (!(std::abs(left) <= drive || across_a_jump)) next.reset();
        }

        // In balance, go on only while a step still halves the missing force.
        if (Largest(state.missing_force) <= kBalanceTolerance * total_weight &&
            !(next && Largest(next->missing_force) < 0.5 * Largest(state.missing_force)))
            break;
        if (next) {
            state = system.InMotionOfItsPose(*std::move(next));
            stiffness.reset();
            hold = std::max(softest, hold / 10.0);
        } else {
            hold *= 4.0;
        }
    }
    return state;
}

// On rails, as SIMPACK starts a solver: the rail is shifted for the target loads in the
// stated state, then the vehicle is given the speed. Nothing moves it otherwise.
configuration::MechanicalAssemblyInput StartOnRails(VehicleAtRest& vehicle, double speed) {
    const auto motion = internal::CalcRollingMotion(vehicle, speed);
    const auto& assembled = *vehicle.assembled;
    const auto& system = assembled.system();
    auto& context = *vehicle.context;
    const VectorXd positions = context.generalized_positions();
    VectorXd stated = VectorXd::Zero(system.continuous_state_size());
    stated.head(positions.size()) = positions;
    stated.segment(positions.size(), vehicle.stated_velocities.size()) = vehicle.stated_velocities;
    system.SetContinuousState(context, stated);
    configuration::CalibrateNominalRailOffsets(
        assembled, context, configuration::ResolveWheelPairPlacements(vehicle.input));

    const auto* contact = assembled.wheel_rail_contact_force_plan();
    const auto radii = contact->CalcEffectiveRollingRadii(
        system.GetMultibodyComponentView(context, system.multibody_component()).context(),
        *contact->CreateWorkspace(), context.wheel_rail_projection_station_hints_meters(),
        context.nominal_rail_offsets_meters());
    VectorXd speeds = motion.speeds;
    for (Eigen::Index mode = 0; mode < speeds.size(); ++mode)
        if (const auto& interface = motion.setting_interfaces[static_cast<std::size_t>(mode)])
            speeds[mode] = speed / radii[*interface];
    RollingVehicle(vehicle, motion).Install({.positions = positions, .speeds = speeds});
    configuration::RecordInitialMotion(assembled, context, vehicle.line ? &*vehicle.line : nullptr,
                                       vehicle.input);
    return std::move(vehicle.input);
}

configuration::MechanicalAssemblyInput StartOnRoad(VehicleAtRest& vehicle, double speed) {
    const auto& assembled = *vehicle.assembled;
    if (const auto* constraints = assembled.system().constraints()) {
        const auto& system = assembled.system();
        const auto view =
            system.GetMultibodyComponentView(*vehicle.context, system.multibody_component());
        constraints->AssemblePositions({}, view.context(), *view.constraint_workspace());
    }
    const auto motion = internal::CalcRollingMotion(vehicle, speed);
    RollingVehicle system(vehicle, motion);
    const SteadyState state = Settle(system, vehicle.total_weight);
    RequireBalance(vehicle, state);
    system.Install(state);
    configuration::RecordInitialState(assembled, *vehicle.context,
                                      vehicle.line ? &*vehicle.line : nullptr, vehicle.input);
    return std::move(vehicle.input);
}

}  // namespace

configuration::MechanicalAssemblyInput SolveRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second) {
    if (!(speed_meters_per_second > 0.0))
        throw std::invalid_argument("a vehicle starts to run at a positive speed");
    VehicleAtRest vehicle(input);
    return internal::HasTyres(vehicle.input) ? StartOnRoad(vehicle, speed_meters_per_second)
                                             : StartOnRails(vehicle, speed_meters_per_second);
}

}  // namespace orvd::equilibrium
