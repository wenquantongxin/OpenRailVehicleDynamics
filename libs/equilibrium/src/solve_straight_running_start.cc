#include "orvd/equilibrium/solve_straight_running_start.h"

#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "steady_state.h"

namespace orvd::equilibrium {
namespace {

using configuration::SolverObjectName;
using Eigen::Matrix3d;
using Eigen::Vector3d;
using Eigen::VectorXd;

void WriteVelocities(const VectorXd& velocities, internal::VehicleOnTrack& vehicle) {
    const auto& model = vehicle.assembled->model();
    const auto& system = vehicle.assembled->system();
    const auto multibody =
        system.GetMultibodyComponentView(*vehicle.context, system.multibody_component());
    const auto start_of = [&](const std::string& joint) {
        return model.GetJointVelocityRange(model.GetJointByName(SolverObjectName(joint))).start();
    };
    for (auto& block : vehicle.input.blocks) {
        for (auto& placed : block.free_bodies) {
            auto* in_world = std::get_if<configuration::WorldBodyInitialState>(&placed);
            auto* on_track = std::get_if<configuration::FreeBodyStartupState>(&placed);
            const auto body = model.GetRigidBodyByName(
                SolverObjectName(in_world ? in_world->world_pose.body_name : on_track->body_name));
            const int start = model.GetFreeBodyVelocityRange(body).start();
            const Matrix3d body_from_world =
                model.CalcPoseInWorld(multibody.context(), body).rotation().transpose();
            const Vector3d turning = body_from_world * velocities.segment<3>(start);
            const Vector3d running = velocities.segment<3>(start + 3);
            if (in_world) {
                in_world->origin_velocity_in_world_meters_per_second = running;
                in_world->angular_velocity_in_body_radians_per_second = turning;
            } else {
                const Matrix3d track_from_world =
                    vehicle.line->EvaluateTrackFrame(on_track->track_station_meters)
                        .pose()
                        .rotation_inertial_from_track()
                        .transpose();
                on_track
                    ->body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second =
                    track_from_world * running;
                on_track
                    ->body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second =
                    turning;
            }
        }
        for (auto& joint : block.revolute_joints)
            joint.angular_rate_radians_per_second = velocities[start_of(joint.joint_name)];
        for (auto& joint : block.ball_rpy_joints)
            joint.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second =
                velocities.segment<3>(start_of(joint.joint_name));
        for (auto& joint : block.prismatic_joints)
            joint.linear_rate_meters_per_second = velocities[start_of(joint.joint_name)];
    }
}

}  // namespace

configuration::MechanicalAssemblyInput SolveStraightRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second) {
    if (!(speed_meters_per_second > 0.0))
        throw std::invalid_argument("a vehicle starts to run at a positive speed");
    internal::VehicleOnTrack vehicle(input);
    if (!vehicle.assembled->wheel_rail_contact_force_plan())
        throw std::invalid_argument("a straight run needs wheels on rails");
    const auto motion = internal::CalcRollingMotion(vehicle, speed_meters_per_second);
    WriteVelocities(internal::Adopt(internal::Settle(vehicle, motion), motion, vehicle), vehicle);
    return std::move(vehicle.input);
}

}  // namespace orvd::equilibrium
