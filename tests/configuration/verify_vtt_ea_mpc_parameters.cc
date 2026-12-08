#include "orvd/configuration/load_vtt_ea_mpc.h"

#include <array>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    const auto asset = orvd::configuration::LoadVttEaMpcFromJsonFile(argv[1]);
    const auto& p = asset.controller;
    if (p.horizon != 30 || p.tracking_weights != std::array{1e9, 1e9, 1e9, 1e10} ||
        p.hinge_force_weight != 0.0001 || p.friction_iterations != 6 ||
        asset.actuator.torque_capacity_per_newton != 0.3373055580854416 ||
        asset.actuator.steering_step_radians != 0.0022 ||
        asset.actuator.torque_step_newton_metres != 1000.0) {
        std::cerr << "EA prediction weights or actuator limits differ from the controller asset\n";
        return 1;
    }
    return 0;
}
