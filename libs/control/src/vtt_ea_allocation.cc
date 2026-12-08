#include "vtt_ea_allocation.h"

#include <algorithm>
#include <cmath>

#include "vtt_ea_solver.h"

namespace orvd::control::internal {
namespace {

Eigen::Vector2d WheelOffset(const VttEaMpcParameters& p, int wheel) {
    return {(wheel < 2 ? 0.5 : -0.5) * p.wheelbase_meters, (wheel % 2 == 0 ? 0.5 : -0.5) * p.track_width_meters};
}

}  // namespace

Eigen::Vector2d MeasuredSectionWrench(const VttEaMpcParameters& p, const VttEaObservation& obs, std::size_t section) {
    Eigen::Vector2d wrench = Eigen::Vector2d::Zero();
    for (int wheel = 0; wheel < 4; ++wheel) {
        const auto offset = WheelOffset(p, wheel);
        const auto angle = obs.applied.angles_radians[2 * section + wheel / 2];
        const auto index = 4 * section + wheel;
        const double fx = obs.applied.torques_newton_metres[index] / p.wheel_radius_meters;
        const double fy = obs.lateral_forces_newtons[index];
        const double body_fx = fx * std::cos(angle) - fy * std::sin(angle);
        const double body_fy = fx * std::sin(angle) + fy * std::cos(angle);
        wrench += Eigen::Vector2d(body_fy, offset.x() * body_fy - offset.y() * body_fx);
    }
    return wrench;
}

void AllocateEaWheels(const VttEaMpcParameters& p, const VttEaObservation& obs, std::size_t section,
                      const EaSectionVelocity& velocity, const Eigen::Vector3d& demand, VttControlCommand& command) {
    // Unknowns are the four torques then the front and rear axle angles.
    Eigen::MatrixXd objective = Eigen::MatrixXd::Zero(11, 6);
    Eigen::VectorXd target = Eigen::VectorXd::Zero(11);
    Eigen::Vector3d force_offset = Eigen::Vector3d::Zero();
    Eigen::Vector4d neutral_steer;
    const double forward = std::abs(velocity.forward) < 0.5 ? (velocity.forward < 0. ? -0.5 : 0.5) : velocity.forward;
    const double stiffness = p.cornering_stiffness_newtons_per_radian;
    for (int wheel = 0; wheel < 4; ++wheel) {
        const auto offset = WheelOffset(p, wheel);
        const int axle = wheel / 2;
        const double delta = obs.applied.angles_radians[2 * section + axle];
        const double cosine = std::cos(delta), sine = std::sin(delta);
        neutral_steer[wheel] = (velocity.left + offset.x() * velocity.yaw_rate) / forward;
        objective.block<3, 1>(0, wheel) =
            Eigen::Vector3d(cosine, sine, offset.x() * sine - offset.y() * cosine) / p.wheel_radius_meters;
        const Eigen::Vector3d lateral_direction(-sine, cosine, offset.x() * cosine + offset.y() * sine);
        objective.block<3, 1>(0, 4 + axle) += stiffness * lateral_direction;
        force_offset -= stiffness * neutral_steer[wheel] * lateral_direction;
        objective(3 + wheel, 4 + axle) = std::sqrt(p.sideslip_weight);
        target[3 + wheel] = std::sqrt(p.sideslip_weight) * neutral_steer[wheel];
    }
    target.head<3>() = demand - force_offset;
    for (int row = 0; row < 3; ++row) {
        const double weight = std::sqrt(p.allocation_force_weights[row]);
        objective.row(row) *= weight;
        target[row] *= weight;
    }
    const Eigen::Map<const Eigen::Vector4d> torque(&obs.applied.torques_newton_metres[4 * section]);
    objective.bottomLeftCorner<4, 4>().diagonal().setConstant(std::sqrt(p.torque_change_weight));
    target.tail<4>() = std::sqrt(p.torque_change_weight) * torque;

    const double force_limit = p.friction_coefficient * p.section_mass_kg * p.gravity_mps2 / 4.;
    const auto capacity = [&](const Eigen::Vector4d& lateral) -> Eigen::Vector4d {
        return (p.wheel_radius_meters * (force_limit * force_limit - lateral.array().square()).max(0.).sqrt())
            .min(p.motor_limit_newton_metres);
    };
    const double torque_step = p.torque_rate_newton_metres_per_second * kVttControlPeriodSeconds;
    const double steer_step = p.steering_rate_radians_per_second * kVttControlPeriodSeconds;
    Eigen::VectorXd lower(6), upper(6);
    for (int axle = 0; axle < 2; ++axle) {
        const double delta = std::clamp(obs.applied.angles_radians[2 * section + axle],
                                        -p.steering_limit_radians, p.steering_limit_radians);
        lower[4 + axle] = std::max(-p.steering_limit_radians, delta - steer_step);
        upper[4 + axle] = std::min(p.steering_limit_radians, delta + steer_step);
    }
    Eigen::Vector4d torque_limit = capacity(Eigen::Map<const Eigen::Vector4d>(&obs.lateral_forces_newtons[4 * section]));
    Eigen::VectorXd solution;
    for (int iteration = 0; iteration < p.friction_iterations; ++iteration) {
        for (int wheel = 0; wheel < 4; ++wheel) {
            // An unreachable friction interval collapses onto the closest reachable torque.
            lower[wheel] = std::clamp(-torque_limit[wheel], torque[wheel] - torque_step, torque[wheel] + torque_step);
            upper[wheel] = std::clamp(torque_limit[wheel], torque[wheel] - torque_step, torque[wheel] + torque_step);
        }
        solution = SolveEaBoxLeastSquares(objective, target, lower, upper);
        Eigen::Vector4d lateral;
        for (int wheel = 0; wheel < 4; ++wheel)
            lateral[wheel] = stiffness * (solution[4 + wheel / 2] - neutral_steer[wheel]);
        const Eigen::Vector4d next_limit = capacity(lateral);
        const double change = (next_limit - torque_limit).cwiseAbs().maxCoeff();
        torque_limit = next_limit;
        if (change <= p.friction_tolerance_newton_metres) break;
    }
    for (int wheel = 0; wheel < 4; ++wheel) {
        const double clipped = std::clamp(solution[wheel], -torque_limit[wheel], torque_limit[wheel]);
        command.torques_newton_metres[4 * section + wheel] =
            std::clamp(clipped, torque[wheel] - torque_step, torque[wheel] + torque_step);
    }
    for (int axle = 0; axle < 2; ++axle) command.angles_radians[2 * section + axle] = solution[4 + axle];
}

}  // namespace orvd::control::internal
