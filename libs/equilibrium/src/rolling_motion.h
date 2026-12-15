#pragma once

#include <Eigen/Core>

#include "vehicle_at_rest.h"

namespace orvd::equilibrium::internal {

// How a vehicle moves without changing its shape: it runs straight on while its
// wheels turn about their axles. Empty for a vehicle at rest.
struct RollingMotion {
    double speed_meters_per_second{};
    Eigen::VectorXd nominal_wheel_speeds;
    // Generalized velocities: all bodies running at 1 m/s, then for every wheel
    // its turning at 1 rad/s while all else keeps still. Free bodies turn in
    // their own axes here, so that the columns do not depend on the pose.
    Eigen::MatrixXd modes;
};

// Finds the modes in the pose the vehicle is in. Throws std::invalid_argument
// when the track changes its direction, grade or superelevation under the
// vehicle, or when the vehicle cannot move like this.
[[nodiscard]] RollingMotion CalcRollingMotion(const VehicleOnTrack& vehicle,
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
