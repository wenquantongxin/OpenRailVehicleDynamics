#pragma once

#include <Eigen/Geometry>

namespace orvd::multibody_constraints::internal {

// Of a body, in the world, the accelerations at zero generalized velocity derivatives.
struct BodyMotion {
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_acceleration{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_acceleration{Eigen::Vector3d::Zero()};
};

inline Eigen::Vector3d VelocityAt(const BodyMotion& body, const Eigen::Vector3d& point) {
    return body.origin_velocity + body.angular_velocity.cross(point - body.origin);
}

inline Eigen::Vector3d AccelerationAt(const BodyMotion& body, const Eigen::Vector3d& point) {
    const Eigen::Vector3d arm = point - body.origin;
    return body.origin_acceleration + body.angular_acceleration.cross(arm) +
           body.angular_velocity.cross(body.angular_velocity.cross(arm));
}

}  // namespace orvd::multibody_constraints::internal
