#include "steady_state.h"

#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace orvd::equilibrium {
namespace {

using configuration::SolverObjectName;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using internal::RollingMotion;
using internal::SteadyState;
using internal::VehicleOnTrack;
using multibody_model::MechanicalCoordinateKind;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;

// Of the total weight, with moments taken over 1 m.
constexpr double kBalanceTolerance = 1e-8;

double Largest(const VectorXd& values) { return values.lpNorm<Eigen::Infinity>(); }

// A vehicle in states of one rolling motion. Steps are small and given in
// generalized velocity coordinates: in m, or in rad.
class RollingVehicle {
  public:
    RollingVehicle(VehicleOnTrack& vehicle, const RollingMotion& motion)
        : vehicle_(vehicle),
          motion_(motion),
          model_(vehicle.assembled->model()),
          velocities_(VectorXd::Zero(model_.num_generalized_velocities())) {
        if (rolls()) shares_ = motion.modes.completeOrthogonalDecomposition().pseudoInverse();
    }

    [[nodiscard]] SteadyState StatedState() {
        return Evaluate({.positions = vehicle_.context->generalized_positions(),
                         .wheel_speeds = motion_.nominal_wheel_speeds});
    }

    [[nodiscard]] SteadyState Moved(const SteadyState& from, VectorXd step) {
        SteadyState next = from;
        if (rolls()) {
            // No force tells the place along the track or the angle of a wheel.
            // What a step has of them changes speeds instead: the common
            // acceleration by g for 1 m, a wheel's speed by the nominal one for
            // 1 rad.
            const VectorXd own = internal::IntoOwnAxes(model_, from.positions, std::move(step));
            const VectorXd share = shares_ * own;
            step = internal::IntoWorldAxes(model_, from.positions, own - motion_.modes * share);
            next.relative_speed_change_per_second +=
                share[0] * vehicle_.input.gravitational_acceleration_meters_per_second_squared /
                motion_.speed_meters_per_second;
            next.wheel_speeds +=
                share.tail(share.size() - 1).cwiseProduct(motion_.nominal_wheel_speeds);
        }
        VectorXd change(from.positions.size());
        model_.MapGeneralizedVelocitiesToPositionDerivatives(Install(from), step, &change);
        next.positions += change;
        for (const auto& block : model_.coordinate_blocks())
            if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
                next.positions.segment<4>(block.positions.start()).normalize();
        return Evaluate(std::move(next));
    }

    // How the missing force changes with a step, by forward differences.
    [[nodiscard]] MatrixXd Stiffness(const SteadyState& state) {
        constexpr double kStep = 1e-7;
        const auto size = state.missing_force.size();
        MatrixXd stiffness(size, size);
        for (Eigen::Index column = 0; column < size; ++column)
            stiffness.col(column) =
                (Moved(state, kStep * VectorXd::Unit(size, column)).missing_force -
                 state.missing_force) /
                kStep;
        return stiffness;
    }

    const MultibodyEvaluationContext& Install(const SteadyState& state) {
        if (rolls())
            velocities_ = internal::IntoWorldAxes(
                model_, state.positions,
                motion_.speed_meters_per_second * motion_.modes.col(0) +
                    motion_.modes.rightCols(state.wheel_speeds.size()) * state.wheel_speeds);
        const auto& system = vehicle_.assembled->system();
        VectorXd values = VectorXd::Zero(system.continuous_state_size());
        values.head(state.positions.size()) = state.positions;
        values.segment(state.positions.size(), velocities_.size()) = velocities_;
        system.SetContinuousState(*vehicle_.context, values);
        return system.GetMultibodyComponentView(*vehicle_.context, system.multibody_component())
            .context();
    }

    [[nodiscard]] const VectorXd& installed_velocities() const { return velocities_; }

  private:
    [[nodiscard]] bool rolls() const { return motion_.modes.cols() != 0; }

    [[nodiscard]] SteadyState Evaluate(SteadyState state) {
        Install(state);
        auto balance = vehicle_.assembled->compiled_plan().CalcGeneralizedForceBalance(
            *vehicle_.context, state.relative_speed_change_per_second * velocities_);
        state.missing_force = balance.Residual();
        state.series_force_rates = std::move(balance.internal_state_derivatives);
        return state;
    }

    VehicleOnTrack& vehicle_;
    const RollingMotion& motion_;
    const MultibodyModel& model_;
    MatrixXd shares_;  // of the rolling motion's modes in a step
    VectorXd velocities_;
};

void RequireBalance(const VehicleOnTrack& vehicle, const RollingMotion& motion,
                    const SteadyState& state) {
    const double tolerance = kBalanceTolerance * vehicle.total_weight;
    const auto& model = vehicle.assembled->model();
    Eigen::Index worst;
    if (Largest(state.missing_force) > tolerance) {
        state.missing_force.cwiseAbs().maxCoeff(&worst);
        const auto owner = std::ranges::find_if(model.coordinate_blocks(), [&](const auto& block) {
            return block.velocities.start() <= worst &&
                   worst < block.velocities.start() + block.velocities.size();
        });
        const bool translation = owner->kind == MechanicalCoordinateKind::kFreeTranslation ||
                                 owner->kind == MechanicalCoordinateKind::kPrismatic;
        throw std::runtime_error(std::format(
            "the vehicle does not settle; in the last state '{}' still lacks {:.3g} {} {}",
            internal::OwnerAddress(vehicle.input, model, *owner), state.missing_force[worst],
            translation ? "N along" : "N m about",
            owner->velocities.size() == 1 ? "its axis"
                                          : std::array{"x", "y", "z"}[static_cast<std::size_t>(
                                                worst - owner->velocities.start())]));
    }
    if (Largest(state.series_force_rates) > tolerance * motion.speed_meters_per_second) {
        state.series_force_rates.cwiseAbs().maxCoeff(&worst);
        throw std::runtime_error(std::format(
            "the vehicle does not run steadily; series element '{}' keeps being worked",
            vehicle.assembled->force_plan().series_force_name(static_cast<int>(worst))));
    }
}

void PlaceOnTrack(const multibody_model::RigidPose& pose, const track_geometry::TrackGeometry& line,
                  configuration::FreeBodyStartupState& body) {
    double& station = body.track_station_meters;
    station = line.ProjectPointOntoSeededBranch(pose.translation(), station).track_station_meters();
    // The projection stops within about 1e-10 m of its root. What that leaves
    // along the track would be lost, and stiff elements would feel it: one more
    // Newton step.
    const auto near = line.EvaluateTrackFrame(station);
    const Vector3d tangent = near.pose().rotation_inertial_from_track().col(0);
    const Vector3d from_line = pose.translation() - near.pose().origin_in_inertial_meters();
    station += tangent.dot(from_line) /
               tangent.dot(near.centerline_derivative_in_inertial_meters_per_meter() +
                           near.track_frame_rotation_rate_in_inertial_radians_per_meter().cross(
                               from_line));

    const auto track = line.EvaluateTrackFrame(station).pose();
    const Eigen::Matrix3d track_from_world = track.rotation_inertial_from_track().transpose();
    const Vector3d offset =
        track_from_world * (pose.translation() - track.origin_in_inertial_meters());
    body.lateral_offset_in_local_track_frame_meters = offset.y();
    body.vertical_offset_in_local_track_frame_meters = offset.z();
    body.rotation_local_track_from_body =
        Eigen::Quaterniond(Eigen::Matrix3d(track_from_world * pose.rotation()));
}

}  // namespace

// Lets the vehicle sink to its place, as in a viscous medium. A step p solves
//
//     hold p + r(q + p) = 0,   r: the missing force,
//
// to first order. The springs `hold` tie every coordinate to where it is. Stiff
// ones make the step short, also for a wheel above its rail, which has no
// stiffness of its own; soft ones make it Newton's.
SteadyState internal::Settle(VehicleOnTrack& vehicle, const RollingMotion& motion) {
    // A free fall is linear and would be accepted at any length. This keeps a
    // wheel from passing through the rail between two evaluations.
    constexpr double kLongestStep = 0.1;
    constexpr int kMostTrials = 300;
    const double softest = 1e-4 * vehicle.total_weight;

    RollingVehicle system(vehicle, motion);
    SteadyState state = system.StatedState();
    double hold = softest;
    std::optional<MatrixXd> stiffness;
    for (int trial = 0; trial < kMostTrials && Largest(state.missing_force) > 0.0; ++trial) {
        if (!stiffness) stiffness = system.Stiffness(state);
        MatrixXd held = *stiffness;
        held.diagonal().array() += hold;
        const VectorXd step = held.partialPivLu().solve(-state.missing_force);

        // Take a step only if it runs against the missing force and if, along it,
        // no more is left of its equation than there was at the start.
        const double drive = -state.missing_force.dot(step);
        std::optional<SteadyState> next;
        if (drive > 0.0 && Largest(step) <= kLongestStep) {
            next = system.Moved(state, step);
            if (!(std::abs((next->missing_force + hold * step).dot(step)) <= drive)) next.reset();
        }

        // In balance, go on only while a step still halves the missing force.
        if (Largest(state.missing_force) <= kBalanceTolerance * vehicle.total_weight &&
            !(next && Largest(next->missing_force) < 0.5 * Largest(state.missing_force)))
            break;
        if (next) {
            state = *std::move(next);
            stiffness.reset();
            hold = std::max(softest, hold / 10.0);
        } else {
            hold *= 4.0;
        }
    }
    RequireBalance(vehicle, motion, state);
    return state;
}

VectorXd internal::Adopt(const SteadyState& state, const RollingMotion& motion,
                         VehicleOnTrack& vehicle) {
    const auto& model = vehicle.assembled->model();
    RollingVehicle rolling(vehicle, motion);
    const auto& multibody = rolling.Install(state);
    const auto pose_of = [&](const std::string& body) {
        return model.CalcPoseInWorld(multibody, model.GetRigidBodyByName(SolverObjectName(body)));
    };
    const auto start_of = [&](const std::string& joint) {
        return model.GetJointPositionRange(model.GetJointByName(SolverObjectName(joint))).start();
    };
    for (auto& block : vehicle.input.blocks) {
        for (auto& placed : block.free_bodies) {
            if (auto* body = std::get_if<configuration::WorldBodyInitialState>(&placed)) {
                const auto pose = pose_of(body->world_pose.body_name);
                body->world_pose.position_meters = pose.translation();
                body->world_pose.rotation_reference_from_body = Eigen::Quaterniond(pose.rotation());
            } else {
                auto& on_track = std::get<configuration::FreeBodyStartupState>(placed);
                PlaceOnTrack(pose_of(on_track.body_name), *vehicle.line, on_track);
            }
        }
        for (auto& joint : block.revolute_joints)
            joint.position_radians = state.positions[start_of(joint.joint_name)];
        for (auto& joint : block.ball_rpy_joints)
            joint.roll_pitch_yaw_angles_radians =
                state.positions.segment<3>(start_of(joint.joint_name));
        for (auto& joint : block.prismatic_joints)
            joint.displacement_meters = state.positions[start_of(joint.joint_name)];
    }

    const auto* contact = vehicle.assembled->wheel_rail_contact_force_plan();
    if (!contact) return rolling.installed_velocities();
    const auto count = static_cast<std::size_t>(contact->interface_count());
    std::vector<multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<forces::WheelRailContactInterfaceObservation> observations(count);
    contact->CalcAppliedForcesAndObservations(multibody, *contact->CreateWorkspace(),
        vehicle.context->wheel_rail_projection_station_hints_meters(), wrenches, observations);
    // The plan keeps the interfaces in the order of their declaration.
    auto observation = observations.begin();
    for (auto& block : vehicle.input.blocks) {
        if (!block.contact) continue;
        auto& loads = block.wheel_pair_target_support_forces;
        const auto& carriers = block.contact->carriers;
        for (const auto& carrier : carriers) loads.push_back({carrier.body_name});
        for (const auto& interface : block.contact->interfaces) {
            const double load = (observation++)->vertical_support_force_on_wheel_newtons;
            RequireSupport(interface.interface_name, load, vehicle.total_weight);
            const auto carrier =
                std::ranges::find(carriers, interface.carrier_name,
                                  &configuration::VehicleContactCarrierDeclaration::carrier_name);
            auto& pair = loads[static_cast<std::size_t>(carrier - carriers.begin())];
            (interface.side == wheel_rail_contact::WheelSide::kLeft
                 ? pair.left_support_force_newtons
                 : pair.right_support_force_newtons) = load;
        }
    }
    return rolling.installed_velocities();
}

}  // namespace orvd::equilibrium
