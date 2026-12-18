#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <vector>

#include "vehicle_at_rest.h"

namespace orvd::equilibrium::internal {

// How a vehicle runs on while its wheels turn about their axles, in one pose. The track
// keeps it straight. On a road it also drifts and turns as its tyres make it.
// Free bodies turn in their own axes here, so that another pose hardly changes it.
struct RollingMotion {
    double speed_meters_per_second;
    // Generalized velocities. First the bodies that run going forward at 1 m/s, on a road
    // then drifting to the left at 1 m/s and turning to the left at 1 rad/s as a whole.
    // Then for every axle its wheels turning at 1 rad/s. What hangs on a wheel keeps from
    // turning if its joints allow it, and is carried along if they do not.
    Eigen::MatrixXd modes;
    // Of the modes, to begin with, and what a step of 1 m or 1 rad changes them by. The
    // speed forward is given.
    Eigen::VectorXd speeds;
    Eigen::VectorXd speed_steps;
    // What the input states besides. It is left as it is.
    Eigen::VectorXd other_velocities;
    // For every mode of an axle on rails, the wheel-rail interface whose contact sets its
    // speed: of the wheels that turn it, the one declared last, as SIMPACK sets the speed by
    // the rail-wheel pair it treats last.
    std::vector<std::optional<std::size_t>> setting_interfaces;
};

// Finds the motion in the pose the vehicle is in. Throws std::invalid_argument when
// it has no wheels or stands on changing track.
[[nodiscard]] RollingMotion CalcRollingMotion(const VehicleAtRest& vehicle,
                                              double speed_meters_per_second);

// The generalized accelerations of a vehicle on a road that keeps all speeds of its rolling
// motion, the third being its turning about the vertical. The velocities of free bodies are given
// in the world's axes and turn with it.
[[nodiscard]] Eigen::VectorXd CalcTurningAccelerations(const VehicleAtRest& vehicle,
                                                       const Eigen::VectorXd& speeds,
                                                       const Eigen::VectorXd& velocities);

// Take the turning of free bodies in a generalized velocity from the world's axes
// into their own, and back.
[[nodiscard]] Eigen::VectorXd IntoOwnAxes(const multibody_model::MultibodyModel& model,
                                          const Eigen::VectorXd& positions,
                                          Eigen::VectorXd velocity);
[[nodiscard]] Eigen::VectorXd IntoWorldAxes(const multibody_model::MultibodyModel& model,
                                            const Eigen::VectorXd& positions,
                                            Eigen::VectorXd velocity);

}  // namespace orvd::equilibrium::internal
