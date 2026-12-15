#include "rolling_motion.h"

#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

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
    std::vector<std::string> bodies;
    for (const auto& block : vehicle.input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies)
            bodies.push_back(body.name);

    // Generalized velocities follow from the velocities of all bodies.
    const int nv = model.num_generalized_velocities();
    const auto rows = static_cast<Eigen::Index>(6 * bodies.size());
    const auto wheel_count = static_cast<Eigen::Index>(wheels.size());
    MatrixXd jacobian(rows, nv), turning(3, nv), running(3, nv);
    MatrixXd wanted = MatrixXd::Zero(rows, 1 + wheel_count);
    for (Eigen::Index row = 0; row < rows; row += 6) {
        const auto& name = bodies[static_cast<std::size_t>(row / 6)];
        const auto body = model.GetRigidBodyByName(configuration::SolverObjectName(name));
        model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            multibody.context(), body, Vector3d::Zero(), &turning, &running);
        jacobian.middleRows<3>(row) = turning;
        jacobian.middleRows<3>(row + 3) = running;
        wanted.block<3, 1>(row + 3, 0) = direction;
        const auto wheel = std::ranges::find(wheels, name, &Wheel::body_name);
        if (wheel != wheels.end())
            wanted.block<3, 1>(row, 1 + (wheel - wheels.begin())) =
                model.CalcPoseInWorld(multibody.context(), body).rotation() * wheel->axle;
    }
    RollingMotion motion{.speed_meters_per_second = speed_meters_per_second,
                         .nominal_wheel_speeds = VectorXd(wheel_count),
                         .modes = jacobian.colPivHouseholderQr().solve(wanted)};
    for (Eigen::Index i = 0; i < wheel_count; ++i)
        motion.nominal_wheel_speeds[i] =
            speed_meters_per_second / wheels[static_cast<std::size_t>(i)].nominal_radius_meters;
    const MatrixXd missed = jacobian * motion.modes - wanted;
    for (Eigen::Index mode = 0; mode < missed.cols(); ++mode)
        if (missed.col(mode).lpNorm<Eigen::Infinity>() > 1e-9)
            throw std::invalid_argument(
                mode == 0 ? "the vehicle cannot move along the track as a whole"
                          : "wheel '" + wheels[static_cast<std::size_t>(mode - 1)].body_name +
                                "' cannot turn about its axle by itself");
    for (auto mode : motion.modes.colwise())
        mode = IntoOwnAxes(model, vehicle.context->generalized_positions(), mode);
    return motion;
}

}  // namespace orvd::equilibrium
