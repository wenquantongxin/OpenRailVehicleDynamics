#include "vtt_ea_prediction.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <unsupported/Eigen/MatrixFunctions>

namespace orvd::control::internal {

EaDiscreteModel DiscretizeEaPlant(const VttEaMpcParameters& p, double speed) {
    // Equating lateral accelerations at each hinge gives C a = 0 for the
    // force-dependent part of a = M^-1 (F + C^T lambda).
    Eigen::Matrix<double, 2, 6> constraints = Eigen::Matrix<double, 2, 6>::Zero();
    for (int hinge = 0; hinge < 2; ++hinge)
        constraints.block<1, 4>(hinge, 2 * hinge) << 1., -p.hinge_distance_meters, -1., -p.hinge_distance_meters;
    Eigen::Vector<double, 6> inverse_mass;
    for (int i = 0; i < 3; ++i)
        inverse_mass.segment<2>(2 * i) << 1. / p.section_mass_kg, 1. / p.yaw_inertia_kg_m2;
    const Eigen::Matrix<double, 2, 6> weighted = constraints * inverse_mass.asDiagonal();
    const Eigen::Matrix<double, 2, 6> hinges = -(weighted * constraints.transpose()).ldlt().solve(weighted);
    const Eigen::Matrix<double, 6, 6> acceleration =
        inverse_mass.asDiagonal() * (Eigen::Matrix<double, 6, 6>::Identity() + constraints.transpose() * hinges);

    // Exact zero-order hold, including the lag between commanded and realised forces.
    const double tau = std::max(p.minimum_lag_seconds, p.relaxation_length_meters / std::max(std::abs(speed), 0.5));
    Eigen::MatrixXd augmented = Eigen::MatrixXd::Zero(20, 20);
    augmented(0, 1) = -speed;
    augmented(4, 5) = speed;
    augmented.block<4, 4>(4, 0).setIdentity();
    augmented.block<1, 6>(0, 8) = acceleration.row(0);
    for (int i = 0; i < 3; ++i) augmented.block<1, 6>(1 + i, 8) = acceleration.row(2 * i + 1);
    augmented.block<6, 6>(8, 8).diagonal().setConstant(-1. / tau);
    augmented.block<6, 6>(8, 14).diagonal().setConstant(1. / tau);
    const Eigen::MatrixXd exponential = (augmented * kVttControlPeriodSeconds).exp();
    return {exponential.topLeftCorner(14, 14), exponential.topRightCorner(14, 6), hinges};
}

EaPrediction::EaPrediction(const VttEaMpcParameters& p, double speed_meters_per_second)
    : speed(speed_meters_per_second) {
    const auto plant = DiscretizeEaPlant(p, speed);
    const int n = p.horizon;
    const Eigen::Vector4d track_scale = Eigen::Map<const Eigen::Vector4d>(p.tracking_weights.data()).cwiseSqrt();
    const auto hinge_scale = std::sqrt(p.hinge_force_weight) * plant.hinge_map;
    least_squares = Eigen::MatrixXd::Zero(12 * n, 6 * n);
    least_squares.middleRows(4 * n, 6 * n).diagonal().setConstant(std::sqrt(p.generalized_force_weight));
    initial_tracking.resize(4 * n, 14);
    initial_hinge.resize(2 * n, 14);

    // A^k maps the initial state to step k; A^(k-1-j) B maps command j to that step.
    Eigen::MatrixXd power = Eigen::MatrixXd::Identity(14, 14);
    for (int k = 0; k < n; ++k) {
        const Eigen::MatrixXd impulse = power * plant.command_transition;
        const Eigen::Matrix<double, 4, 6> tracking = track_scale.asDiagonal() * impulse.middleRows<4>(4);
        const Eigen::Matrix<double, 2, 6> hinge = hinge_scale * impulse.bottomRows<6>();
        for (int j = 0; j + k < n; ++j) {
            least_squares.block<4, 6>(4 * (j + k), 6 * j) = tracking;
            least_squares.block<2, 6>(10 * n + 2 * (j + k), 6 * j) = hinge;
        }
        power *= plant.state_transition;
        initial_tracking.middleRows<4>(4 * k) = power.middleRows<4>(4);
        initial_hinge.middleRows<2>(2 * k) = hinge_scale * power.bottomRows<6>();
    }

    const double slew = p.steering_rate_radians_per_second * kVttControlPeriodSeconds;
    const double torque_step = p.torque_rate_newton_metres_per_second * kVttControlPeriodSeconds;
    const double df = 4. * p.cornering_stiffness_newtons_per_radian * slew;
    const double dm = df * p.wheelbase_meters / 2. + 4. * torque_step / p.wheel_radius_meters * p.track_width_meters / 2.;
    bound = Eigen::Vector2d(p.lateral_force_limit_newtons, p.yaw_moment_limit_newton_metres).replicate(3 * n, 1);
    increment = Eigen::Vector2d(df, dm).replicate(3 * n, 1);
}

}  // namespace orvd::control::internal
