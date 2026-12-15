#include "orvd/equilibrium/solve_static_equilibrium.h"

#include <Eigen/LU>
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

#include "vehicle_at_rest.h"

namespace orvd::equilibrium {
namespace {

using configuration::AssembledVehicleSystem;
using configuration::MechanicalAssemblyInput;
using configuration::SolverObjectName;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MechanicalCoordinateKind;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;
using system_assembly::SystemRuntimeContext;

// Of the total weight, with moments taken over 1 m.
constexpr double kBalanceTolerance = 1e-8;

double Largest(const VectorXd& values) { return values.lpNorm<Eigen::Infinity>(); }

struct Pose {
    VectorXd positions;
    VectorXd missing_force;  // the generalized force still missing for rest
};

// The system at rest as a function of its positions. Motions are small and given
// in generalized velocity coordinates: in m, or in rad.
class SystemAtRest {
  public:
    SystemAtRest(const AssembledVehicleSystem& assembled, SystemRuntimeContext& context)
        : assembled_(assembled),
          context_(context),
          state_(assembled.system().continuous_state_size()),
          no_acceleration_(VectorXd::Zero(assembled.model().num_generalized_velocities())) {
        assembled.system().CopyContinuousState(context, state_);
    }

    [[nodiscard]] Pose StatedPose() {
        return Evaluate(state_.head(assembled_.model().num_generalized_positions()));
    }

    [[nodiscard]] Pose Moved(const Pose& pose, const VectorXd& motion) {
        const auto& model = assembled_.model();
        VectorXd change(pose.positions.size());
        model.MapGeneralizedVelocitiesToPositionDerivatives(Place(pose.positions), motion, &change);
        VectorXd positions = pose.positions + change;
        for (const auto& block : model.coordinate_blocks())
            if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
                positions.segment<4>(block.positions.start()).normalize();
        return Evaluate(std::move(positions));
    }

    // How the missing force changes with a motion, by forward differences.
    [[nodiscard]] MatrixXd Stiffness(const Pose& pose) {
        constexpr double kMotion = 1e-7;
        const auto size = pose.missing_force.size();
        MatrixXd stiffness(size, size);
        for (Eigen::Index column = 0; column < size; ++column)
            stiffness.col(column) =
                (Moved(pose, kMotion * VectorXd::Unit(size, column)).missing_force -
                 pose.missing_force) /
                kMotion;
        return stiffness;
    }

    const MultibodyEvaluationContext& Place(const VectorXd& positions) {
        const auto& system = assembled_.system();
        state_.head(positions.size()) = positions;
        system.SetContinuousState(context_, state_);
        return system.GetMultibodyComponentView(context_, system.multibody_component()).context();
    }

  private:
    [[nodiscard]] Pose Evaluate(VectorXd positions) {
        Place(positions);
        return {std::move(positions),
                assembled_.compiled_plan()
                    .CalcGeneralizedForceBalance(context_, no_acceleration_)
                    .Residual()};
    }

    const AssembledVehicleSystem& assembled_;
    SystemRuntimeContext& context_;
    VectorXd state_;
    VectorXd no_acceleration_;
};

// Lets the vehicle sink to its place, as in a viscous medium. A step p solves
//
//     hold p + r(q + p) = 0,   r: the missing force,
//
// to first order. The springs `hold` tie every coordinate to where it is. Stiff
// ones make the step short, also for a wheel above its rail, which has no
// stiffness of its own; soft ones make it Newton's.
Pose Settle(SystemAtRest& system, double total_weight) {
    // A free fall is linear and would be accepted at any length. This keeps a
    // wheel from passing through the rail between two evaluations.
    constexpr double kLongestStep = 0.1;
    constexpr int kMostTrials = 300;
    const double softest = 1e-4 * total_weight;

    Pose pose = system.StatedPose();
    double hold = softest;
    std::optional<MatrixXd> stiffness;
    for (int trial = 0; trial < kMostTrials && Largest(pose.missing_force) > 0.0; ++trial) {
        if (!stiffness) stiffness = system.Stiffness(pose);
        MatrixXd held = *stiffness;
        held.diagonal().array() += hold;
        const VectorXd step = held.partialPivLu().solve(-pose.missing_force);

        // The step has to follow the unbalanced force, and along it no more may
        // be left of the step's equation than drove it.
        const double drive = -pose.missing_force.dot(step);
        std::optional<Pose> next;
        if (drive > 0.0 && Largest(step) <= kLongestStep) {
            next = system.Moved(pose, step);
            if (!(std::abs((next->missing_force + hold * step).dot(step)) <= drive)) next.reset();
        }

        // In balance, go on only while a step still halves the missing force.
        if (Largest(pose.missing_force) <= kBalanceTolerance * total_weight &&
            !(next && Largest(next->missing_force) < 0.5 * Largest(pose.missing_force)))
            break;
        if (next) {
            pose = *std::move(next);
            stiffness.reset();
            hold = std::max(softest, hold / 10.0);
        } else {
            hold *= 4.0;
        }
    }
    return pose;
}

void RequireBalance(const MechanicalAssemblyInput& input, const MultibodyModel& model,
                    const VectorXd& missing_force, double total_weight) {
    if (Largest(missing_force) <= kBalanceTolerance * total_weight) return;
    Eigen::Index worst;
    missing_force.cwiseAbs().maxCoeff(&worst);
    const auto owner = std::ranges::find_if(model.coordinate_blocks(), [&](const auto& block) {
        return block.velocities.start() <= worst &&
               worst < block.velocities.start() + block.velocities.size();
    });
    const bool translation = owner->kind == MechanicalCoordinateKind::kFreeTranslation ||
                             owner->kind == MechanicalCoordinateKind::kPrismatic;
    throw std::runtime_error(std::format(
        "found no pose in which the vehicle rests; in the last one '{}' still lacks {:.3g} {} {}",
        internal::OwnerAddress(input, model, *owner), missing_force[worst],
        translation ? "N along" : "N m about",
        owner->velocities.size() == 1 ? "its axis"
                                      : std::array{"x", "y", "z"}[static_cast<std::size_t>(
                                            worst - owner->velocities.start())]));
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

void WritePositions(const MultibodyModel& model, const MultibodyEvaluationContext& context,
                    const VectorXd& positions, const track_geometry::TrackGeometry* line,
                    MechanicalAssemblyInput& settled) {
    const auto pose_of = [&](const std::string& body) {
        return model.CalcPoseInWorld(context, model.GetRigidBodyByName(SolverObjectName(body)));
    };
    const auto start_of = [&](const std::string& joint) {
        return model.GetJointPositionRange(model.GetJointByName(SolverObjectName(joint))).start();
    };
    for (auto& block : settled.blocks) {
        for (auto& placed : block.free_bodies) {
            if (auto* body = std::get_if<configuration::WorldBodyInitialState>(&placed)) {
                const auto pose = pose_of(body->world_pose.body_name);
                body->world_pose.position_meters = pose.translation();
                body->world_pose.rotation_reference_from_body = Eigen::Quaterniond(pose.rotation());
            } else {
                auto& on_track = std::get<configuration::FreeBodyStartupState>(placed);
                PlaceOnTrack(pose_of(on_track.body_name), *line, on_track);
            }
        }
        for (auto& joint : block.revolute_joints)
            joint.position_radians = positions[start_of(joint.joint_name)];
        for (auto& joint : block.ball_rpy_joints)
            joint.roll_pitch_yaw_angles_radians = positions.segment<3>(start_of(joint.joint_name));
        for (auto& joint : block.prismatic_joints)
            joint.displacement_meters = positions[start_of(joint.joint_name)];
    }
}

void WriteWheelLoads(const forces::WheelRailContactForcePlan& contact,
                     const MultibodyEvaluationContext& multibody,
                     const SystemRuntimeContext& context, double total_weight,
                     MechanicalAssemblyInput& settled) {
    const auto count = static_cast<std::size_t>(contact.interface_count());
    std::vector<multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<forces::WheelRailContactInterfaceObservation> observations(count);
    contact.CalcAppliedForcesAndObservations(multibody, *contact.CreateWorkspace(),
                                             context.wheel_rail_projection_station_hints_meters(),
                                             wrenches, observations);
    // The plan keeps the interfaces in the order of their declaration.
    auto observation = observations.begin();
    for (auto& block : settled.blocks) {
        if (!block.contact) continue;
        auto& loads = block.wheel_pair_target_support_forces;
        const auto& carriers = block.contact->carriers;
        for (const auto& carrier : carriers) loads.push_back({carrier.body_name});
        for (const auto& interface : block.contact->interfaces) {
            const double load = (observation++)->vertical_support_force_on_wheel_newtons;
            internal::RequireSupport(interface.interface_name, load, total_weight);
            const auto carrier =
                std::ranges::find(carriers, interface.carrier_name,
                                  &configuration::VehicleContactCarrierDeclaration::carrier_name);
            auto& pair = loads[static_cast<std::size_t>(carrier - carriers.begin())];
            (interface.side == wheel_rail_contact::WheelSide::kLeft
                 ? pair.left_support_force_newtons
                 : pair.right_support_force_newtons) = load;
        }
    }
}

}  // namespace

MechanicalAssemblyInput SolveStaticEquilibrium(const MechanicalAssemblyInput& input) {
    configuration::RequireNominalForces(input);
    auto settled = internal::RelaxSeriesElements(input);
    for (auto& block : settled.blocks) block.wheel_pair_target_support_forces.clear();
    if (settled.contact) settled.contact->rail_profile_reference_vertical_offset_meters = 0.0;
    auto on_smooth_track = settled;
    if (on_smooth_track.track) on_smooth_track.track->irregularity = nullptr;
    const auto assembled = configuration::AssembleMechanicalModel(on_smooth_track);
    internal::RequireNoTyres(*assembled);
    const auto& model = assembled->model();

    std::optional<track_geometry::TrackGeometry> line;
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    std::vector<configuration::ResolvedBodyPlacement> placements;
    const auto context =
        internal::MakeContextWithoutRates(settled, *assembled, line ? &*line : nullptr, placements);

    const double total_weight = internal::TotalWeight(input);
    SystemAtRest at_rest(*assembled, *context);
    const Pose pose = Settle(at_rest, total_weight);
    RequireBalance(input, model, pose.missing_force, total_weight);

    const auto& multibody = at_rest.Place(pose.positions);
    WritePositions(model, multibody, pose.positions, line ? &*line : nullptr, settled);
    if (const auto* contact = assembled->wheel_rail_contact_force_plan())
        WriteWheelLoads(*contact, multibody, *context, total_weight, settled);
    return settled;
}

}  // namespace orvd::equilibrium
