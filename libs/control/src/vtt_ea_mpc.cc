#include "orvd/control/vtt_ea_mpc.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "orvd/control/vtt_ea_reference_path.h"
#include "vtt_ea_allocation.h"
#include "vtt_ea_prediction.h"
#include "vtt_ea_solver.h"

namespace orvd::control {
namespace {

internal::EaSectionVelocity SectionVelocity(const std::array<double, 18>& state, std::size_t section) {
    const double heading = state[3 * section + 2];
    const double vx = state[9 + 3 * section], vy = state[10 + 3 * section];
    return {std::cos(heading) * vx + std::sin(heading) * vy,
            -std::sin(heading) * vx + std::cos(heading) * vy, state[11 + 3 * section]};
}

struct FirstMove {
    internal::EaQpResult solution;
    bool cold_fallback{};
};

FirstMove SelectFirstMove(const internal::EaPrediction& prediction, const Eigen::VectorXd& target,
                          const std::vector<double>& accepted_sequence) {
    const auto& bound = prediction.bound;
    Eigen::VectorXd lower = -prediction.increment, upper = prediction.increment;
    Eigen::VectorXd start = Eigen::VectorXd::Zero(bound.size()), warm = start;
    if (!accepted_sequence.empty()) {
        const Eigen::Map<const Eigen::VectorXd> previous(accepted_sequence.data(), bound.size());
        const Eigen::Vector<double, 6> anchor =
            previous.head<6>().cwiseMax(-bound.head<6>()).cwiseMin(bound.head<6>());
        lower.head<6>() += anchor;
        upper.head<6>() += anchor;
        start = anchor.replicate(bound.size() / 6, 1);
        warm.head(bound.size() - 6) = previous.tail(bound.size() - 6);
        warm.tail<6>() = previous.tail<6>();
        Eigen::VectorXd increments = warm;
        increments.tail(bound.size() - 6) -= warm.head(bound.size() - 6);
        const bool feasible = (warm.cwiseAbs().array() <= bound.array() + 1e-9).all() &&
                              (increments.array() <= upper.array() + 1e-6).all() &&
                              (increments.array() >= lower.array() - 1e-6).all();
        if (feasible) warm = warm.cwiseMax(-bound).cwiseMin(bound);
        else warm = start;
    }
    auto solve = [&](const Eigen::VectorXd& initial) {
        return internal::SolveEaRateQp(prediction.least_squares, target, -bound, bound, lower, upper, initial);
    };
    auto current = solve(warm);
    if (!current.accepted()) {
        auto cold = solve(start);
        if (cold.accepted() || cold.cost < current.cost) return {std::move(cold), true};
    }
    return {std::move(current), false};
}

}  // namespace

VttEaMpcController::VttEaMpcController(const VttEaMpcParameters& parameters) : parameters_(parameters) {
    if (parameters_.horizon <= 0 || parameters_.friction_iterations <= 0)
        throw std::invalid_argument("prediction horizon and friction iteration count must be positive");
}

VttEaMpcResult VttEaMpcController::Step(const VttEaObservation& obs, const VttEaReferencePath& path,
                                        double target_speed, const VttEaMpcState& previous) const {
    const auto& p = parameters_;
    const auto preview = path.Preview(obs.planar_state, p.hinge_distance_meters, p.horizon, kVttControlPeriodSeconds);
    std::array<internal::EaSectionVelocity, 3> velocity;
    Eigen::Vector<double, 14> initial = Eigen::Vector<double, 14>::Zero();
    for (std::size_t i = 0; i < velocity.size(); ++i) {
        velocity[i] = SectionVelocity(obs.planar_state, i);
        initial[1 + i] = velocity[i].yaw_rate;
        initial.segment<2>(8 + 2 * i) = internal::MeasuredSectionWrench(p, obs, i);
    }
    initial[0] = velocity[0].left;
    VttEaMpcResult result;
    auto prediction = previous.prediction;
    double model_speed = prediction ? prediction->speed : target_speed;
    if (std::abs(velocity[0].forward - model_speed) > 0.05) model_speed = std::max(velocity[0].forward, 0.5);
    if (!prediction || model_speed != prediction->speed)
        prediction = std::make_shared<internal::EaPrediction>(p, model_speed);
    result.next_state.prediction = prediction;
    Eigen::VectorXd target = Eigen::VectorXd::Zero(12 * p.horizon);
    target.head(4 * p.horizon) = -prediction->initial_tracking * initial;
    for (int step = 0; step < p.horizon; ++step) {
        for (int output = 0; output < 4; ++output) {
            double& residual = target[4 * step + output];
            residual = (preview[step][output] + residual) * std::sqrt(p.tracking_weights[output]);
        }
    }
    target.tail(2 * p.horizon) = -prediction->initial_hinge * initial;
    auto move = SelectFirstMove(*prediction, target, previous.accepted_force_sequence);
    const auto& sequence = move.solution.x;
    result.qp_accepted = move.solution.accepted();
    result.cold_fallback = move.cold_fallback;
    if (result.qp_accepted) result.next_state.accepted_force_sequence.assign(sequence.data(), sequence.data() + sequence.size());
    else result.next_state.accepted_force_sequence = previous.accepted_force_sequence;
    const double force_limit = p.longitudinal_force_limit_newtons;
    const double integral_limit = force_limit / std::max(p.speed_integral_gain, 1e-9);
    for (std::size_t i = 0; i < velocity.size(); ++i) {
        const double error = target_speed - velocity[i].forward;
        double& integral = result.next_state.speed_error_integrals_meters[i];
        integral = std::clamp(previous.speed_error_integrals_meters[i] + error * kVttControlPeriodSeconds,
                              -integral_limit, integral_limit);
        const double longitudinal = std::clamp(p.speed_proportional_gain * error + p.speed_integral_gain * integral,
                                               -force_limit, force_limit);
        internal::AllocateEaWheels(p, obs, i, velocity[i], {longitudinal, sequence[2 * i], sequence[2 * i + 1]},
                                   result.command);
    }
    return result;
}

}  // namespace orvd::control
