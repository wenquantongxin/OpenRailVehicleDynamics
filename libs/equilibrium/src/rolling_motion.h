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
    // Then one column per independent wheel speed, at 1 rad/s, with the motion that follows:
    // it meets the constraints and keeps elastic deformations unchanged where that is possible
    // (see SolveRunningStart).
    Eigen::MatrixXd modes;
    // Initial speeds of the modes. The forward speed is given.
    Eigen::VectorXd speeds;
    // How much a unit step changes each speed, allowing for the fastest
    // component of the motion that follows a wheel.
    Eigen::VectorXd speed_steps;
    // The stated motion left after removing rolling in these same modes and
    // fitting what remains to the same conditions.
    Eigen::VectorXd other_velocities;
    // For every mode of an axle on rails, the wheel-rail interface whose contact sets its
    // speed: of the wheels that turn it, the one declared last, as SIMPACK sets the speed by
    // the rail-wheel pair it treats last.
    std::vector<std::optional<std::size_t>> setting_interfaces;
};

// Finds the motion in the current pose. When settling on a road, carry the
// motion left after removing rolling in the initial pose, in the bodies' axes.
// Throws std::invalid_argument without wheels or on changing track.
[[nodiscard]] RollingMotion CalcRollingMotion(
    const VehicleAtRest& vehicle, double speed_meters_per_second,
    const Eigen::VectorXd* initial_other_velocities = nullptr);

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
