#include "orvd/configuration/initial_positions.h"

#include "orvd/multibody_model/multibody_model.h"

namespace orvd::configuration {

void CalcInitialGeneralizedPositions(const multibody_model::MultibodyModel& model,
                                     const InitialPositions& world_positions,
                                     Eigen::Ref<Eigen::VectorXd> q) {
    for (const auto& body : world_positions.free_bodies) {
        const int start =
            model.GetFreeBodyPositionRange(model.GetRigidBodyByName(body.body_name)).start();
        const auto& rotation = body.rotation_reference_from_body;
        q.segment<4>(start) << rotation.w(), rotation.x(), rotation.y(), rotation.z();
        q.segment<3>(start + 4) = body.position_meters;
    }
    const auto joint_start = [&](const std::string& name) {
        return model.GetJointPositionRange(model.GetJointByName(name)).start();
    };
    for (const auto& joint : world_positions.revolute_joints) {
        q[joint_start(joint.joint_name)] = joint.position_radians;
    }
    for (const auto& joint : world_positions.ball_rpy_joints) {
        q.segment<3>(joint_start(joint.joint_name)) = joint.roll_pitch_yaw_angles_radians;
    }
    for (const auto& joint : world_positions.prismatic_joints) {
        q[joint_start(joint.joint_name)] = joint.displacement_meters;
    }
}

}  // namespace orvd::configuration
