#include "rolling_motion.h"

#include <Eigen/Geometry>
#include <Eigen/QR>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyModel;

VectorXd Turned(const MultibodyModel& model, const VectorXd& positions, VectorXd velocity,
                bool into_own_axes) {
    for (const auto& block : model.coordinate_blocks()) {
        if (block.kind != multibody_model::MechanicalCoordinateKind::kFreeQuaternion) continue;
        const auto q = positions.segment<4>(block.positions.start());
        const Eigen::Quaterniond world_from_body(q[0], q[1], q[2], q[3]);
        const Vector3d turning = velocity.segment<3>(block.velocities.start());
        velocity.segment<3>(block.velocities.start()) =
            (into_own_axes ? world_from_body.conjugate() : world_from_body) * turning;
    }
    return velocity;
}

}  // namespace

VectorXd internal::IntoOwnAxes(const MultibodyModel& model, const VectorXd& positions,
                               VectorXd velocity) {
    return Turned(model, positions, std::move(velocity), true);
}

VectorXd internal::IntoWorldAxes(const MultibodyModel& model, const VectorXd& positions,
                                 VectorXd velocity) {
    return Turned(model, positions, std::move(velocity), false);
}

internal::RollingMotion internal::CalcRollingMotion(const VehicleAtRest& vehicle,
                                                    double speed_meters_per_second) {
    const auto& model = vehicle.assembled->model();
    const auto& system = vehicle.assembled->system();
    const auto multibody =
        system.GetMultibodyComponentView(*vehicle.context, system.multibody_component());
    const auto wheels = CollectWheels(vehicle.input);
    if (wheels.empty()) throw std::invalid_argument("a straight run needs wheels on rails");
    const Vector3d direction = CalcTrackDirection(vehicle.input, *vehicle.line);
    const int nv = model.num_generalized_velocities();
    const auto wheel_count = static_cast<Eigen::Index>(wheels.size());
    const auto body_of = [&](const std::string& address) {
        return model.GetRigidBodyByName(configuration::SolverObjectName(address));
    };
    const auto velocity_of = [&](const std::string& joint) {
        return model
            .GetJointVelocityRange(model.GetJointByName(configuration::SolverObjectName(joint)))
            .start();
    };
    RollingMotion motion{.speed_meters_per_second = speed_meters_per_second,
                         .nominal_wheel_speeds = VectorXd(wheel_count),
                         .modes = MatrixXd::Zero(nv, 1 + wheel_count),
                         .other_velocities = vehicle.stated_velocities};

    MatrixXd turning(3 * model.num_rigid_bodies(), nv), angular(3, nv), linear(3, nv);
    Eigen::Index row = 0;
    for (const auto& block : vehicle.input.blocks) {
        for (const auto& body : block.mechanics.rigid_bodies) {
            model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                multibody.context(), body_of(body.name), Vector3d::Zero(), &angular, &linear);
            turning.middleRows<3>(row) = angular;
            row += 3;
        }
        for (const auto& placed : block.free_bodies)
            if (const auto* body = std::get_if<configuration::FreeBodyStartupState>(&placed)) {
                const int running =
                    model.GetFreeBodyVelocityRange(body_of(body->body_name)).start() + 3;
                motion.modes.block<3, 1>(running, 0) = direction;
                auto stated = motion.other_velocities.segment<3>(running);
                stated -= direction.dot(stated) * direction;
            }
    }

    MatrixXd by_joints = turning;
    for (const auto& block : model.coordinate_blocks())
        if (std::holds_alternative<multibody_model::RigidBodyHandle>(block.owner))
            by_joints.middleCols(block.velocities.start(), block.velocities.size()).setZero();

    for (Eigen::Index i = 0; i < wheel_count; ++i) {
        const auto& wheel = wheels[static_cast<std::size_t>(i)];
        const auto body = body_of(wheel.body_name);
        const Vector3d axle =
            model.CalcPoseInWorld(multibody.context(), body).rotation() * wheel.axle;
        auto mode = motion.modes.col(1 + i);
        MatrixXd others = by_joints;
        if (wheel.joint_name) {
            mode[velocity_of(*wheel.joint_name)] = 1.0;
            others.col(velocity_of(*wheel.joint_name)).setZero();
        } else {
            mode.segment<3>(model.GetFreeBodyVelocityRange(body).start()) = axle;
        }
        // The other joints keep all else from turning: an axle box wholly, and what they
        // can hold back only in part by least squares.
        mode += others.completeOrthogonalDecomposition().solve(-turning * mode).eval();

        model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            multibody.context(), body, Vector3d::Zero(), &angular, &linear);
        motion.other_velocities -= axle.dot(angular * vehicle.stated_velocities) * mode;
        motion.nominal_wheel_speeds[i] = speed_meters_per_second / wheel.nominal_radius_meters;
    }

    const VectorXd& positions = vehicle.context->generalized_positions();
    for (auto mode : motion.modes.colwise()) mode = IntoOwnAxes(model, positions, mode);
    motion.other_velocities = IntoOwnAxes(model, positions, std::move(motion.other_velocities));
    return motion;
}

}  // namespace orvd::equilibrium
