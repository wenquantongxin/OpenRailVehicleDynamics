#include "rolling_motion.h"

#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace orvd::equilibrium {
namespace {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using internal::VehicleOnTrack;
using multibody_model::MultibodyModel;

// Directions and velocities that agree up to rounding.
constexpr double kRounding = 1e-9;

Vector3d StraightTrackDirection(const VehicleOnTrack& vehicle) {
    std::optional<Matrix3d> first;
    for (const auto& block : vehicle.input.blocks)
        for (const auto& placed : block.free_bodies) {
            const auto* body = std::get_if<configuration::FreeBodyStartupState>(&placed);
            if (!body) continue;
            const auto track = vehicle.line->EvaluateTrackFrame(body->track_station_meters);
            const Matrix3d rotation = track.pose().rotation_inertial_from_track();
            if (!first) first = rotation;
            if ((rotation - *first).norm() > kRounding ||
                track.track_frame_rotation_rate_in_inertial_radians_per_meter().norm() > kRounding)
                throw std::invalid_argument(
                    "a straight run needs track of one direction, grade and superelevation under "
                    "the whole vehicle; it changes at '" +
                    body->body_name + "'");
        }
    return first->col(0);
}

// A body that rolls on rails, with its axle in its own axes. The axle points to
// the left, so that the wheel turns forward at a positive speed.
struct Wheel {
    std::string body_name;
    Vector3d axle;
};

std::vector<Wheel> CollectWheels(const forces::WheelRailContactForcePlan& contact) {
    std::vector<Wheel> wheels;
    for (int i = 0; i < contact.interface_count(); ++i) {
        const auto& interface = contact.interface_definition(i);
        if (std::ranges::find(wheels, interface.wheel_body_name, &Wheel::body_name) != wheels.end())
            continue;
        for (int c = 0; c < contact.carrier_count(); ++c)
            if (const auto& carrier = contact.carrier_definition(c);
                carrier.carrier_name == interface.carrier_name)
                // A wheel and its carrier have the axle in common.
                wheels.push_back({interface.wheel_body_name,
                                  -carrier.rotation_body_from_nonspinning_wheel_profile.col(1)});
    }
    return wheels;
}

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

internal::RollingMotion internal::CalcRollingMotion(const VehicleOnTrack& vehicle,
                                                    double speed_meters_per_second) {
    const auto& model = vehicle.assembled->model();
    const auto& system = vehicle.assembled->system();
    const auto multibody =
        system.GetMultibodyComponentView(*vehicle.context, system.multibody_component());
    const Vector3d direction = StraightTrackDirection(vehicle);
    const auto wheels = CollectWheels(*vehicle.assembled->wheel_rail_contact_force_plan());
    std::vector<std::string> bodies;
    for (const auto& block : vehicle.input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies)
            bodies.push_back(configuration::SolverObjectName(body.name));

    // Generalized velocities follow from the velocities of all bodies.
    const int nv = model.num_generalized_velocities();
    const auto rows = static_cast<Eigen::Index>(6 * bodies.size());
    const auto wheel_count = static_cast<Eigen::Index>(wheels.size());
    MatrixXd jacobian(rows, nv), turning(3, nv), running(3, nv);
    MatrixXd wanted = MatrixXd::Zero(rows, 1 + wheel_count);
    for (Eigen::Index row = 0; row < rows; row += 6) {
        const auto& name = bodies[static_cast<std::size_t>(row / 6)];
        const auto body = model.GetRigidBodyByName(name);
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
                         .nominal_wheel_speeds = VectorXd::Constant(
                             wheel_count, speed_meters_per_second /
                                              vehicle.input.contact->wheel
                                                  .nominal_rolling_radius_meters),
                         .modes = jacobian.colPivHouseholderQr().solve(wanted)};
    const MatrixXd missed = jacobian * motion.modes - wanted;
    for (Eigen::Index mode = 0; mode < missed.cols(); ++mode)
        if (missed.col(mode).lpNorm<Eigen::Infinity>() > kRounding)
            throw std::invalid_argument(
                mode == 0 ? "the vehicle cannot move along the track as a whole"
                          : "wheel '" + wheels[static_cast<std::size_t>(mode - 1)].body_name +
                                "' cannot turn about its axle by itself");
    for (auto mode : motion.modes.colwise())
        mode = IntoOwnAxes(model, vehicle.context->generalized_positions(), mode);
    return motion;
}

}  // namespace orvd::equilibrium
