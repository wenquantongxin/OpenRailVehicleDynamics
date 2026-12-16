#pragma once

#include <Eigen/Core>

#include "vehicle_at_rest.h"

namespace orvd::equilibrium::internal {

// How a vehicle runs straight on while its wheels turn about their axles, in one pose.
// Empty for a vehicle at rest. Free bodies turn in their own axes here, so that another
// pose can only change the rates of joints between a wheel and what hangs on it.
struct RollingMotion {
    double speed_meters_per_second{};
    Eigen::VectorXd nominal_wheel_speeds;
    // Generalized velocities: the bodies placed on the track running along it at
    // 1 m/s, then for every wheel its turning at 1 rad/s. What hangs on a wheel keeps
    // from turning if its joints allow it, and is carried along if they do not.
    Eigen::MatrixXd modes;
    // What the input states besides. It is left as it is.
    Eigen::VectorXd other_velocities;
};

// Finds the motion in the pose the vehicle is in. Throws std::invalid_argument when
// it has no wheels or stands on changing track.
[[nodiscard]] RollingMotion CalcRollingMotion(const VehicleAtRest& vehicle,
                                              double speed_meters_per_second);

// Take the turning of free bodies in a generalized velocity from the world's axes
// into their own, and back.
[[nodiscard]] Eigen::VectorXd IntoOwnAxes(const multibody_model::MultibodyModel& model,
                                          const Eigen::VectorXd& positions,
                                          Eigen::VectorXd velocity);
[[nodiscard]] Eigen::VectorXd IntoWorldAxes(const multibody_model::MultibodyModel& model,
                                            const Eigen::VectorXd& positions,
                                            Eigen::VectorXd velocity);

}  // namespace orvd::equilibrium::internal
