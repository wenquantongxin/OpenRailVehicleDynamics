#include "rolling_motion.h"

#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using internal::VehicleAtRest;
using multibody_model::MechanicalCoordinateBlock;
using multibody_model::MechanicalCoordinateKind;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;
using multibody_model::RigidBodyHandle;

// From a road, which is level.
const Vector3d kUp = -Vector3d::UnitZ();

// A column of RollingMotion, with all turning in the world's axes.
struct Mode {
    VectorXd velocities;
    double speed;
    double speed_step;
    std::optional<std::size_t> setting_interface{};
};

VectorXd Turned(const MultibodyModel& model, const VectorXd& positions, VectorXd velocity,
                bool into_own_axes) {
    for (const auto& block : model.coordinate_blocks()) {
        if (block.kind != MechanicalCoordinateKind::kFreeQuaternion) continue;
        const auto q = positions.segment<4>(block.positions.start());
        const Eigen::Quaterniond world_from_body(q[0], q[1], q[2], q[3]);
        const Vector3d turning = velocity.segment<3>(block.velocities.start());
        velocity.segment<3>(block.velocities.start()) =
            (into_own_axes ? world_from_body.conjugate() : world_from_body) * turning;
    }
    return velocity;
}

// Calls `visit` for every free body with where its generalized velocities start: the three
// of its turning, then the three of its origin.
void VisitFreeBodies(const MultibodyModel& model, auto visit) {
    for (const auto& block : model.coordinate_blocks())
        if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
            visit(std::get<RigidBodyHandle>(block.owner), block.velocities.start());
}

// The bodies placed on the track run along it.
std::vector<Mode> RunAlongTrack(const VehicleAtRest& vehicle, double speed) {
    const auto& model = vehicle.assembled->model();
    const Vector3d direction = internal::CalcTrackDirection(vehicle.input, *vehicle.line);
    VectorXd forward = VectorXd::Zero(model.num_generalized_velocities());
    for (const auto& block : vehicle.input.blocks)
        for (const auto& placed : block.free_bodies)
            if (const auto* on_track = std::get_if<configuration::FreeBodyStartupState>(&placed)) {
                const auto body =
                    model.GetRigidBodyByName(configuration::SolverObjectName(on_track->body_name));
                forward.segment<3>(model.GetFreeBodyVelocityRange(body).start() + 3) = direction;
            }
    return {{std::move(forward), speed, 0.0}};
}

// All free bodies run, forward being where the x axis of the first one points.
std::vector<Mode> RunOnRoad(const VehicleAtRest& vehicle, const MultibodyEvaluationContext& context,
                            double speed) {
    const auto& model = vehicle.assembled->model();
    VectorXd forward = VectorXd::Zero(model.num_generalized_velocities());
    VectorXd left = forward, turning = forward;
    std::optional<multibody_model::RigidPose> first;
    VisitFreeBodies(model, [&](RigidBodyHandle body, int start) {
        const auto pose = model.CalcPoseInWorld(context, body);
        if (!first) first = pose;
        const Vector3d to_the_left = kUp.cross(first->rotation().col(0)).normalized();
        forward.segment<3>(start + 3) = to_the_left.cross(kUp);
        left.segment<3>(start + 3) = to_the_left;
        turning.segment<3>(start) = kUp;
        turning.segment<3>(start + 3) = kUp.cross(pose.translation() - first->translation());
    });
    // A step of 1 rad makes the turn take a sideways acceleration of g.
    const double turn = vehicle.input.gravitational_acceleration_meters_per_second_squared / speed;
    return {{std::move(forward), speed, 0.0},
            {std::move(left), 0.0, speed},
            {std::move(turning), 0.0, turn}};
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
    if (wheels.empty()) throw std::invalid_argument("a run needs wheels on rails or on a road");
    const bool on_road = HasTyres(vehicle.input);
    auto modes = on_road ? RunOnRoad(vehicle, multibody.context(), speed_meters_per_second)
                         : RunAlongTrack(vehicle, speed_meters_per_second);
    VectorXd other_velocities = vehicle.stated_velocities;

    const int nv = model.num_generalized_velocities();
    MatrixXd turning(3 * model.num_rigid_bodies(), nv), angular(3, nv), linear(3, nv);
    const auto calc_turning_of = [&](const std::string& body_name) {
        const auto body = model.GetRigidBodyByName(configuration::SolverObjectName(body_name));
        model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            multibody.context(), body, Vector3d::Zero(), &angular, &linear);
        return body;
    };
    Eigen::Index row = 0;
    for (const auto& block : vehicle.input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies) {
            calc_turning_of(body.name);
            turning.middleRows<3>(row) = angular;
            row += 3;
        }
    const auto count_bodies_turned_by = [&](const MechanicalCoordinateBlock& block) {
        int count = 0;
        for (Eigen::Index r = 0; r < turning.rows(); r += 3)
            count += !turning.block(r, block.velocities.start(), 3, block.velocities.size())
                          .isZero(0.0);
        return count;
    };

    std::vector<const MechanicalCoordinateBlock*> axles;
    const std::size_t first_axle = modes.size();
    // The wheels on rails come first, in the order of the interfaces of the contact plan.
    for (std::size_t index = 0; index < wheels.size(); ++index) {
        const auto& wheel = wheels[index];
        const auto on_rails = wheel.nominal_radius_meters ? std::optional(index) : std::nullopt;
        const auto body = calc_turning_of(wheel.body_name);
        const auto pose = model.CalcPoseInWorld(multibody.context(), body);
        const Vector3d axle = pose.rotation() * wheel.axle;

        // Of the joints and the free body that turn a wheel, it rolls in the one that turns
        // the fewest bodies. The others keep still, and so do all other free bodies.
        const MechanicalCoordinateBlock* own = nullptr;
        MatrixXd by_others = turning;
        for (const auto& block : model.coordinate_blocks()) {
            const int start = block.velocities.start(), size = block.velocities.size();
            const bool turns_wheel = !angular.middleCols(start, size).isZero(0.0);
            if (turns_wheel || std::holds_alternative<RigidBodyHandle>(block.owner))
                by_others.middleCols(start, size).setZero();
            if (turns_wheel &&
                (!own || count_bodies_turned_by(block) < count_bodies_turned_by(*own)))
                own = &block;
        }
        // Wheels on one axle roll as one.
        if (!own) continue;
        if (const auto known = std::ranges::find(axles, own); known != axles.end()) {
            if (on_rails) modes[first_axle + (known - axles.begin())].setting_interface = on_rails;
            continue;
        }
        axles.push_back(own);
        VectorXd rolling = VectorXd::Zero(nv);
        if (const int start = own->velocities.start();
            own->kind == MechanicalCoordinateKind::kFreeQuaternion)
            rolling.segment<3>(start) = axle;
        else
            rolling[start] = std::copysign(1.0, axle.dot(angular.col(start)));
        // The other joints keep all else from turning: an axle box wholly, and what they
        // can hold back only in part by least squares.
        rolling += by_others.completeOrthogonalDecomposition().solve(-turning * rolling).eval();

        // What a wheel turns about the vertical on a road may be the turning of the vehicle.
        Vector3d across = axle;
        if (on_road) across.z() = 0.0;
        other_velocities -=
            across.dot(angular * vehicle.stated_velocities) / across.dot(axle) * rolling;
        const double speed =
            speed_meters_per_second /
            wheel.nominal_radius_meters.value_or(kUp.dot(pose.translation()));
        modes.push_back({std::move(rolling), speed, speed, on_rails});
    }

    VisitFreeBodies(model, [&](RigidBodyHandle, int start) {
        auto running = other_velocities.segment<3>(start + 3);
        if (on_road) {
            running.head<2>().setZero();
            other_velocities[start + 2] = 0.0;
        } else {
            const Vector3d forward = modes.front().velocities.segment<3>(start + 3);
            running -= forward.dot(running) * forward;
        }
    });

    const VectorXd& positions = vehicle.context->generalized_positions();
    const auto count = static_cast<Eigen::Index>(modes.size());
    RollingMotion motion{
        .speed_meters_per_second = speed_meters_per_second,
        .modes = MatrixXd(nv, count),
        .speeds = VectorXd(count),
        .speed_steps = VectorXd(count),
        .other_velocities = IntoOwnAxes(model, positions, std::move(other_velocities)),
        .setting_interfaces = {}};
    for (Eigen::Index i = 0; i < count; ++i) {
        auto& mode = modes[static_cast<std::size_t>(i)];
        motion.modes.col(i) = IntoOwnAxes(model, positions, std::move(mode.velocities));
        motion.speeds[i] = mode.speed;
        motion.speed_steps[i] = mode.speed_step;
        motion.setting_interfaces.push_back(mode.setting_interface);
    }
    return motion;
}

VectorXd internal::CalcTurningAccelerations(const VehicleAtRest& vehicle, const VectorXd& speeds,
                                            const VectorXd& velocities) {
    VectorXd accelerations = VectorXd::Zero(velocities.size());
    if (!HasTyres(vehicle.input)) return accelerations;
    const Vector3d turning = speeds[2] * kUp;
    VisitFreeBodies(vehicle.assembled->model(), [&](RigidBodyHandle, int start) {
        for (const int part : {start, start + 3})
            accelerations.segment<3>(part) = turning.cross(Vector3d(velocities.segment<3>(part)));
    });
    return accelerations;
}

}  // namespace orvd::equilibrium
