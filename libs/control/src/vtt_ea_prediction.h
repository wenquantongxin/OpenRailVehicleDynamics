#pragma once

#include <Eigen/Core>

#include "orvd/control/vtt_ea_mpc.h"

namespace orvd::control::internal {

// [lead vy, three yaw rates, lead y, three headings, six realised forces].
struct EaDiscreteModel {
    Eigen::MatrixXd state_transition;
    Eigen::MatrixXd command_transition;
    Eigen::Matrix<double, 2, 6> hinge_map;
};

EaDiscreteModel DiscretizeEaPlant(const VttEaMpcParameters& parameters, double speed);

struct EaPrediction {
    double speed;
    Eigen::MatrixXd least_squares;
    Eigen::MatrixXd initial_tracking;
    Eigen::MatrixXd initial_hinge;
    Eigen::VectorXd bound;
    Eigen::VectorXd increment;

    EaPrediction(const VttEaMpcParameters& parameters, double speed_meters_per_second);
};

}  // namespace orvd::control::internal
