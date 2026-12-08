#include "vtt_ea_prediction.h"

#include <cmath>
#include <cstdio>

int main() {
    using namespace orvd::control;
    VttEaMpcParameters parameters;
    parameters.section_mass_kg = 1000.;
    parameters.yaw_inertia_kg_m2 = 1300.;
    parameters.hinge_distance_meters = 2.;
    parameters.relaxation_length_meters = 0.5;
    parameters.minimum_lag_seconds = 0.02;
    constexpr double speed = 5.;
    const auto model = internal::DiscretizeEaPlant(parameters, speed);
    const double duration = kVttControlPeriodSeconds;
    const double tau = parameters.relaxation_length_meters / speed;
    const double response = -std::expm1(-duration / tau);
    // Identical lateral force steps translate all sections together.
    Eigen::Vector<double, 6> command;
    command << 1000., 0., 1000., 0., 1000., 0.;
    const Eigen::VectorXd state = model.command_transition * command;
    Eigen::Vector<double, 14> expected = Eigen::Vector<double, 14>::Zero();
    expected[0] = duration - tau * response;
    expected[4] = duration * duration / 2. - tau * duration + tau * tau * response;
    expected.tail<6>() = command * response;
    if ((expected - state).cwiseAbs().maxCoeff() > 1e-12 || (model.hinge_map * command).norm() > 1e-12) {
        std::fputs("uniform lateral forcing must follow the integrated relaxation law without hinge reactions\n", stderr);
        return 1;
    }
    // Oppose two hinge reactions at the section centres, with the corresponding moment arms.
    const double first = 7., second = -4., arm = parameters.hinge_distance_meters;
    command << -first, arm * first, first - second, arm * (first + second), second, arm * second;
    expected.setZero();
    expected.tail<6>() = command;
    if ((model.hinge_map * command - Eigen::Vector2d(first, second)).norm() > 1e-12 ||
        (model.state_transition * expected + model.command_transition * command - expected).norm() > 1e-12) {
        std::fputs("balanced hinge and applied forces must leave all mechanical coordinates at rest\n", stderr);
        return 1;
    }
    return 0;
}
