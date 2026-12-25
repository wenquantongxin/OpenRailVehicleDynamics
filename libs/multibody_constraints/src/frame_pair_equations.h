#pragma once

#include <Eigen/Core>
#include <array>
#include <string>
#include <vector>

#include "orvd/multibody_constraints/frame_pair_constraint.h"
#include "orvd/multibody_model/multibody_rigid_pose.h"

namespace orvd::multibody_constraints {

// One equation between bodies A and B. Its rate is
//     force_direction . (v_B - v_A) + torque_direction . (w_B - w_A)
// with both velocities taken at the origin of the second frame. A unit multiplier is therefore that
// force and torque on B there, and their opposites on A at the same point of space.
struct BodyPairEquation {
    double position_error{};
    Eigen::Vector3d force_direction{Eigen::Vector3d::Zero()};
    Eigen::Vector3d torque_direction{Eigen::Vector3d::Zero()};
    double acceleration_bias{};
};

struct FramePairEquations {
    std::array<BodyPairEquation, 6> equations;
    int count{};
};

// Of a body, in the world, the accelerations at zero generalized velocity derivatives.
struct BodyMotion {
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_acceleration{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_acceleration{Eigen::Vector3d::Zero()};
};

// The translations first, then the rotations, in the order of NameHeldDirections.
//
// A rotation that is held altogether is measured by the sines of its angle, which also vanish at
// half a turn. Where positions are closed from afar it is measured `by_angle` instead: the error
// is the angle itself about each axis of the first frame, and its rate the relative spin about
// that axis, which is right for small angles and leads to the same way round from any other.
// The biases are then of no use.
[[nodiscard]] FramePairEquations DescribeFramePair(const FramePairConstraint& constraint,
                                                   const multibody_model::RigidPose& first_pose,
                                                   const multibody_model::RigidPose& second_pose,
                                                   const BodyMotion& first_body,
                                                   const BodyMotion& second_body,
                                                   bool by_angle = false);

[[nodiscard]] std::vector<std::string> NameHeldDirections(const FramePairConstraint& constraint);

}  // namespace orvd::multibody_constraints
