#pragma once

#include <Eigen/Dense>

#include "orvd/multibody_model/multibody_model_handles.h"

namespace orvd::multibody_model {

/// A point fixed to a named rigid body, expressed in that body's own frame.
///
/// This is the wrench-application identity behind a model-frame origin. Keeping
/// the body and point together prevents a caller from pairing a frame's
/// kinematics with a different wrench application point.
struct BodyFixedPoint {
    RigidBodyHandle body;
    Eigen::Vector3d position_in_body_frame_meters;
};

/// A spatial force on a rigid body at body-fixed point Q, expressed in E.
/// The torque is about Q; Q is both the application point and moment reference.
struct AppliedBodyWrench {
    RigidBodyHandle body;
    Eigen::Vector3d point_position_in_body_frame_meters;
    FrameHandle expressed_in_frame;
    Eigen::Vector3d torque_about_point_newton_metres;
    Eigen::Vector3d force_newtons;
};

struct AppliedRevoluteJointTorque {
    JointHandle joint;
    double torque_newton_metres{};
};

struct AppliedPrismaticJointForce {
    JointHandle joint;
    double force_newtons{};
};

/// Wrench transmitted by the declared parent to the declared child. Both
/// vectors use world axes; the torque is about the child joint frame origin.
struct JointReaction {
    JointHandle joint;
    Eigen::Vector3d force_in_world_newtons;
    Eigen::Vector3d torque_in_world_newton_metres;
};

}  // namespace orvd::multibody_model
