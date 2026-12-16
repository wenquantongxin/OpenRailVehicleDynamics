#include "steady_state.h"

#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <utility>

#include "orvd/equilibrium/solution_not_found.h"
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
    VectorXd wheel_speeds;
    double relative_speed_change_per_second{};
    VectorXd missing_force{};         // the generalized force still missing
    VectorXd internal_force_rates{};  // in N/s
};

// A vehicle in states of one rolling motion. Steps are small and given in
// generalized velocity coordinates: in m, or in rad.
class RollingVehicle {
  public:
    RollingVehicle(VehicleAtRest& vehicle, const RollingMotion& motion)
        : vehicle_(vehicle),
          motion_(motion),
          model_(vehicle.assembled->model()),
          velocities_(VectorXd::Zero(model_.num_generalized_velocities())) {
        if (rolls()) shares_ = motion.modes.completeOrthogonalDecomposition().pseudoInverse();
    }

    [[nodiscard]] SteadyState StatedState() {
        return Evaluate({.positions = vehicle_.context->generalized_positions(),
                         .wheel_speeds = motion_.nominal_wheel_speeds});
    }

    [[nodiscard]] SteadyState Moved(const SteadyState& from, VectorXd step) {
        SteadyState next = from;
        if (rolls()) {
            // No force tells the place along the track or the angle of a wheel.
            // What a step has of them changes speeds instead: the common
            // acceleration by g for 1 m, a wheel's speed by the nominal one for
            // 1 rad.
            const VectorXd own = internal::IntoOwnAxes(model_, from.positions, std::move(step));
            const VectorXd share = shares_ * own;
            step = internal::IntoWorldAxes(model_, from.positions, own - motion_.modes * share);
            next.relative_speed_change_per_second +=
                share[0] * vehicle_.input.gravitational_acceleration_meters_per_second_squared /
                motion_.speed_meters_per_second;
            next.wheel_speeds +=
                share.tail(share.size() - 1).cwiseProduct(motion_.nominal_wheel_speeds);
        }
        VectorXd change(from.positions.size());
        model_.MapGeneralizedVelocitiesToPositionDerivatives(Install(from), step, &change);
        next.positions += change;
        for (const auto& block : model_.coordinate_blocks())
            if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
                next.positions.segment<4>(block.positions.start()).normalize();
        return Evaluate(std::move(next));
    }

    // The state in the motion that belongs to its pose. At which rate a joint keeps what
    // hangs on a wheel from turning may depend on the angles of the joints in between.
    [[nodiscard]] SteadyState InMotionOfItsPose(SteadyState state) {
        if (!rolls()) return state;
        Install(state);
        motion_.modes =
            internal::CalcRollingMotion(vehicle_, motion_.speed_meters_per_second).modes;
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

    // Puts the vehicle into the state, without internal forces.
    const MultibodyEvaluationContext& Install(const SteadyState& state) {
        if (rolls())
            velocities_ = internal::IntoWorldAxes(
                model_, state.positions,
                motion_.speed_meters_per_second * motion_.modes.col(0) +
                    motion_.modes.rightCols(state.wheel_speeds.size()) * state.wheel_speeds);
        const auto& system = vehicle_.assembled->system();
        VectorXd values = VectorXd::Zero(system.continuous_state_size());
        values.head(state.positions.size()) = state.positions;
        auto velocities = values.segment(state.positions.size(), velocities_.size());
        velocities = velocities_;
        if (rolls())
            velocities +=
                internal::IntoWorldAxes(model_, state.positions, motion_.other_velocities);
        system.SetContinuousState(*vehicle_.context, values);
        return system.GetMultibodyComponentView(*vehicle_.context, system.multibody_component())
            .context();
    }

  private:
    [[nodiscard]] bool rolls() const { return motion_.modes.cols() != 0; }

    [[nodiscard]] SteadyState Evaluate(SteadyState state) {
        Install(state);
        auto balance = vehicle_.assembled->compiled_plan().CalcGeneralizedForceBalance(
            *vehicle_.context, state.relative_speed_change_per_second * velocities_);
        state.missing_force = balance.Residual();
        state.internal_force_rates = std::move(balance.internal_state_derivatives);
        return state;
    }

    VehicleAtRest& vehicle_;
    RollingMotion motion_;
    const MultibodyModel& model_;
    MatrixXd shares_;      // of the rolling motion's modes in a step
    VectorXd velocities_;  // in the rolling motion's modes
};

void RequireBalance(const VehicleAtRest& vehicle, const RollingMotion& motion,
                    const SteadyState& state) {
    const double tolerance = kBalanceTolerance * vehicle.total_weight;
    const auto& model = vehicle.assembled->model();
    Eigen::Index worst;
    if (Largest(state.missing_force) > tolerance) {
        state.missing_force.cwiseAbs().maxCoeff(&worst);
        const auto owner = std::ranges::find_if(model.coordinate_blocks(), [&](const auto& block) {
            return block.velocities.start() <= worst &&
                   worst < block.velocities.start() + block.velocities.size();
        });
        const bool translation =
            CoordinateFamilyOf(owner->kind) ==
            multibody_model::MechanicalCoordinateFamily::kTranslation;
        throw SolutionNotFound(std::format(
            "the vehicle does not settle; in the last state the generalized force residual of "
            "'{}' is {:.3g} {} {}",
            configuration::CoordinateOwnerAddress(vehicle.input, model, *owner),
            state.missing_force[worst],
            translation ? "N along" : "N m about",
            owner->velocities.size() == 1 ? "its axis"
                                          : std::array{"x", "y", "z"}[static_cast<std::size_t>(
                                                worst - owner->velocities.start())]));
    }
    if (Largest(state.internal_force_rates) > tolerance * motion.speed_meters_per_second) {
        state.internal_force_rates.cwiseAbs().maxCoeff(&worst);
        throw SolutionNotFound(std::format(
            "the vehicle does not run steadily; series element '{}' keeps being worked",
            vehicle.assembled->force_plan().series_force_name(static_cast<int>(worst))));
    }
}

// Lets the vehicle sink to its place, as in a viscous medium. A step p solves
//
//     hold p + r(q + p) = 0,   r: the missing force,
//
// to first order. The springs `hold` tie every coordinate to where it is. Stiff
// ones make the step short, also for a wheel above its rail, which has no
// stiffness of its own; soft ones make it Newton's.
SteadyState Settle(RollingVehicle& system, double total_weight) {
    // A free fall is linear and would be accepted at any length. Less than the
    // height of a flange keeps a wheel from passing through the rail between two
    // evaluations.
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
        // no more is left of its equation than there was at the start. Where a
        // contact patch splits in two, the force jumps, and even a short step may
        // find the vehicle driven on harder than before. Then go across.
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

}  // namespace

configuration::MechanicalAssemblyInput internal::SolveSteadyState(VehicleAtRest vehicle,
                                                                  const RollingMotion& motion) {
    RollingVehicle system(vehicle, motion);
    const SteadyState state = Settle(system, vehicle.total_weight);
    RequireBalance(vehicle, motion, state);
    system.Install(state);
    configuration::RecordInitialState(*vehicle.assembled, *vehicle.context,
                                      vehicle.line ? &*vehicle.line : nullptr, vehicle.input);
    const auto loads = CalcWheelLoads(*vehicle.assembled, *vehicle.context);
    RequireLoadedWheels(loads, vehicle.total_weight, vehicle.input);
    RecordWheelLoads(loads, vehicle.input);
    return std::move(vehicle.input);
}

}  // namespace orvd::equilibrium
