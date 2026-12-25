#include "frame_pair_equations.h"

#include <Eigen/Geometry>
#include <initializer_list>

namespace orvd::multibody_constraints {
namespace {

using Eigen::Vector3d;

Vector3d VelocityAt(const BodyMotion& body, const Vector3d& point) {
    return body.origin_velocity + body.angular_velocity.cross(point - body.origin);
}

Vector3d AccelerationAt(const BodyMotion& body, const Vector3d& point) {
    const Vector3d arm = point - body.origin;
    return body.origin_acceleration + body.angular_acceleration.cross(arm) +
           body.angular_velocity.cross(body.angular_velocity.cross(arm));
}

}  // namespace

FramePairEquations DescribeFramePair(const FramePairConstraint& constraint,
                                     const multibody_model::RigidPose& first_pose,
                                     const multibody_model::RigidPose& second_pose,
                                     const BodyMotion& first_body, const BodyMotion& second_body,
                                     bool by_angle) {
    FramePairEquations result;
    const auto append = [&result](const BodyPairEquation& equation) {
        result.equations[static_cast<std::size_t>(result.count++)] = equation;
    };

    const Vector3d point = second_pose.translation();
    const Vector3d offset = point - first_pose.translation();
    const Vector3d relative_velocity =
        VelocityAt(second_body, point) - VelocityAt(first_body, point);
    // As the first body sees it, which turns.
    const Vector3d relative_acceleration =
        AccelerationAt(second_body, point) - AccelerationAt(first_body, point) -
        2.0 * first_body.angular_velocity.cross(relative_velocity);
    for (int axis = 0; axis < 3; ++axis) {
        if (!constraint.origins_held_along[static_cast<std::size_t>(axis)]) continue;
        const Vector3d direction = first_pose.rotation().col(axis);
        append({direction.dot(offset), direction, Vector3d::Zero(),
                direction.dot(relative_acceleration)});
    }

    // A rotation is held by products of an axis of each frame. For small turns each sum below is
    // the angle about one axis of the first frame.
    struct AxisProduct {
        double weight;
        int first_axis, second_axis;
    };
    const Vector3d relative_spin = second_body.angular_velocity - first_body.angular_velocity;
    const Vector3d relative_spin_rate =
        second_body.angular_acceleration - first_body.angular_acceleration;
    const auto hold = [&](std::initializer_list<AxisProduct> products) {
        BodyPairEquation equation;
        for (const auto& [weight, first_axis, second_axis] : products) {
            const Vector3d on_first = first_pose.rotation().col(first_axis);
            const Vector3d on_second = second_pose.rotation().col(second_axis);
            const Vector3d normal = on_second.cross(on_first);
            equation.position_error += weight * on_first.dot(on_second);
            equation.torque_direction += weight * normal;
            equation.acceleration_bias +=
                weight *
                (relative_spin_rate.dot(normal) +
                 relative_spin.dot(second_body.angular_velocity.cross(on_second).cross(on_first) +
                                   on_second.cross(first_body.angular_velocity.cross(on_first))));
        }
        append(equation);
    };
    constexpr int x = 0, y = 1, z = 2;
    switch (constraint.held_rotation) {
        case HeldRotation::kNothing:
            break;
        case HeldRotation::kFirstXPerpendicularToSecondY:
            hold({{-1.0, x, y}});
            break;
        case HeldRotation::kZAxesParallel:
            hold({{-1.0, y, z}});
            hold({{1.0, x, z}});
            break;
        case HeldRotation::kEverything:
            hold({{0.5, z, y}, {-0.5, y, z}});
            hold({{0.5, x, z}, {-0.5, z, x}});
            hold({{0.5, y, x}, {-0.5, x, y}});
            if (by_angle) {
                const Eigen::AngleAxisd turn(
                    Eigen::Matrix3d(first_pose.rotation().transpose() * second_pose.rotation()));
                for (int axis = 0; axis < 3; ++axis) {
                    auto& equation =
                        result.equations[static_cast<std::size_t>(result.count - 3 + axis)];
                    equation.position_error = turn.angle() * turn.axis()[axis];
                    equation.torque_direction = first_pose.rotation().col(axis);
                }
            }
            break;
    }
    return result;
}

std::vector<std::string> NameHeldDirections(const FramePairConstraint& constraint) {
    std::vector<std::string> names;
    for (std::size_t axis = 0; axis < 3; ++axis)
        if (constraint.origins_held_along[axis])
            names.push_back(std::string("along ") + "xyz"[axis]);
    switch (constraint.held_rotation) {
        case HeldRotation::kNothing:
            break;
        case HeldRotation::kFirstXPerpendicularToSecondY:
            names.emplace_back("between the first x and the second y axis");
            break;
        case HeldRotation::kZAxesParallel:
            names.insert(names.end(), {"about x", "about y"});
            break;
        case HeldRotation::kEverything:
            names.insert(names.end(), {"about x", "about y", "about z"});
            break;
    }
    return names;
}

}  // namespace orvd::multibody_constraints
