#pragma once

#include <Eigen/Geometry>
#include <string>
#include <vector>

namespace orvd::multibody_model {
class MultibodyModel;
}

namespace orvd::configuration {

struct FreeBodyInitialPose {
    std::string body_name;
    Eigen::Vector3d position_meters{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation_reference_from_body{Eigen::Quaterniond::Identity()};
};

struct RevoluteJointInitialPosition {
    std::string joint_name;
    double position_radians{};
};

struct BallRpyJointInitialPosition {
    std::string joint_name;
    Eigen::Vector3d roll_pitch_yaw_angles_radians{Eigen::Vector3d::Zero()};
};

struct PrismaticJointInitialPosition {
    std::string joint_name;
    double displacement_meters{};
};

struct InitialPositions {
    std::vector<FreeBodyInitialPose> free_bodies;
    std::vector<RevoluteJointInitialPosition> revolute_joints;
    std::vector<BallRpyJointInitialPosition> ball_rpy_joints;
    std::vector<PrismaticJointInitialPosition> prismatic_joints;
};

// Writes the complete named world poses and joint coordinates in model order.
void CalcInitialGeneralizedPositions(const multibody_model::MultibodyModel& model,
                                     const InitialPositions& world_positions,
                                     Eigen::Ref<Eigen::VectorXd> generalized_positions);

}  // namespace orvd::configuration
