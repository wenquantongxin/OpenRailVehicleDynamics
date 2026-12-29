#include "orvd/forces/wheel_rail_contact_force_plan.h"

#include <omp.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <format>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "evaluation_worker_count.h"
#include "orvd/forces/track_irregularity_on_line.h"

// The parallel regions below are load-bearing. A toolchain can accept an
// OpenMP-looking flag, link an OpenMP runtime, and still drop every pragma:
// Clang's -fopenmp=libgomp does exactly that, with no diagnostic, and the
// resulting binary answers omp_* queries plausibly while running serial.
// Refuse that build here instead of qualifying it.
#ifndef _OPENMP
#error "OpenMP compile semantics are required: _OPENMP is not defined"
#endif

#include "orvd/multibody_model/multibody_frame_spatial_velocity.h"
#include "orvd/multibody_model/multibody_rigid_pose.h"
#include "orvd/wheel_rail_contact/contact_wrench.h"
#include "orvd/wheel_rail_contact/roll_yaw_pitch.h"

namespace orvd::forces {
namespace {

using multibody_model::AppliedBodyWrench;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;
using wheel_rail_contact::BuildContactPoseScalars;
using wheel_rail_contact::ContactPoseScalars;
using wheel_rail_contact::RailProfileFrame;
using wheel_rail_contact::RailProfileOriginMode;
using wheel_rail_contact::ResolveRollYawPitch;
using wheel_rail_contact::ResolveRollYawPitchRates;
using wheel_rail_contact::RollYawPitchAngles;
using wheel_rail_contact::RollYawPitchRates;
using wheel_rail_contact::SpatialWrench;
using wheel_rail_contact::TrackIrregularityField;
using wheel_rail_contact::WheelContactLoad;
using wheel_rail_contact::WheelProfileRigidMotion;
using wheel_rail_contact::WheelRailContactInput;
using wheel_rail_contact::WheelSide;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("wheel-rail contact force plan: " + detail);
}

Eigen::Matrix3d RotationAboutX(double radians) {
    return Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitX())
        .toRotationMatrix();
}

Eigen::Matrix3d RotationAboutZ(double radians) {
    return Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitZ())
        .toRotationMatrix();
}

void RequireFinite(const Eigen::Vector3d& value, std::string_view what) {
    if (!value.allFinite()) {
        std::string message("wheel-rail contact force plan: ");
        message.append(what);
        message += " is not finite";
        throw std::runtime_error(message);
    }
}

void RequireFinite(const Eigen::Matrix3d& value, std::string_view what) {
    if (!value.allFinite()) {
        std::string message("wheel-rail contact force plan: ");
        message.append(what);
        message += " is not finite";
        throw std::runtime_error(message);
    }
}

std::string SideName(WheelSide side) {
    return side == WheelSide::kRight ? "right" : "left";
}

std::array<std::uint64_t, 36> MakeContactInputKey(
    const WheelRailContactInput& input) {
    // Keep this centralized list in lockstep with WheelRailContactInput and
    // its nested value types. Do not replace it with a raw comparison of
    // Eigen objects or structure padding.
    std::array<std::uint64_t, 36> key{};
    std::size_t slot = 0;
    const auto append = [&key, &slot](double value) {
        key[slot++] = std::bit_cast<std::uint64_t>(value);
    };
    const auto append_values = [&append](const double* values,
                                         std::size_t count) {
        for (std::size_t index = 0; index < count; ++index) {
            append(values[index]);
        }
    };

    append(input.pose.roll_radians);
    append(input.pose.yaw_radians);
    append(input.pose.lateral_offset_meters);
    append(input.pose.vertical_raise_meters);
    append_values(input.rail_frame.origin_track_meters.data(), 3);
    append_values(input.rail_frame.rotation_track_from_profile.data(), 9);
    append_values(input.wheel.origin_track_meters.data(), 3);
    append_values(input.wheel.rotation_track_from_profile.data(), 9);
    append_values(
        input.wheel.origin_velocity_track_meters_per_second.data(), 3);
    append_values(
        input.wheel.angular_velocity_track_radians_per_second.data(), 3);
    append(input.wheel.station_rate_meters_per_second);
    append(input.wheel.creep_reference_rotation_rate_radians_per_second);
    return key;
}

}  // namespace

WheelRailContactForceWorkspace::WheelRailContactForceWorkspace(
    const WheelRailContactForcePlan* issuer, std::size_t carrier_count,
    std::size_t interface_count, std::size_t interfaces_per_solver_call)
    : issuer_(issuer),
      projection_station_hints_meters_(carrier_count),
      interfaces_per_solver_call_(interfaces_per_solver_call),
      interface_evaluation_caches_(interface_count),
      carriers_(carrier_count),
      interfaces_(interface_count),
      prepared_(interface_count),
      solver_tasks_(interface_count),
      pending_wrenches_(interface_count),
      pending_interface_observations_(interface_count),
      pending_failures_(interface_count) {
    for (int i = 0; i < issuer->carrier_count(); ++i) {
        projection_station_hints_meters_[static_cast<std::size_t>(i)] =
            issuer->initial_projection_station_meters(i);
    }
}

WheelRailContactForceWorkspace::~WheelRailContactForceWorkspace() = default;

void WheelRailContactForceWorkspace::SetCoreCount(std::optional<std::uint64_t> core_count) {
    if (core_count == 0) Reject("core count must be positive");
    core_count_ = core_count;
}

void WheelRailContactForceWorkspace::SetProjectionStationHints(
    std::span<const double> stations_meters) {
    if (stations_meters.size() != projection_station_hints_meters_.size()) {
        Reject("the projection-hint span has " + std::to_string(stations_meters.size()) +
               " entries, but this workspace has " +
               std::to_string(projection_station_hints_meters_.size()) + " carriers");
    }
    if (stations_meters.data() != projection_station_hints_meters_.data()) {
        std::copy(stations_meters.begin(), stations_meters.end(),
                  projection_station_hints_meters_.begin());
    }
}

void WheelRailContactForceWorkspace::UpdateProjectionStationHints(
    const MultibodyEvaluationContext& context) {
    issuer_->CalcProjectionStationHints(context, *this, projection_station_hints_meters_,
                                        projection_station_hints_meters_);
}

void internal::SeedExactWheelRailContactEvaluationCaches(
    const WheelRailContactForceWorkspace& source,
    WheelRailContactForceWorkspace& destination) {
    if (source.issuer_ == nullptr || source.issuer_ != destination.issuer_ ||
        source.interface_evaluation_caches_.size() !=
            destination.interface_evaluation_caches_.size()) {
        throw std::invalid_argument(
            "wheel-rail contact force plan: exact cache seed workspaces do "
            "not belong to the same frozen plan");
    }
    if (source.is_for_distinct_finite_difference_method_ !=
        destination.is_for_distinct_finite_difference_method_) {
        return;
    }
    for (std::size_t ordinal = 0;
         ordinal < source.interface_evaluation_caches_.size(); ++ordinal) {
        const auto& source_cache =
            source.interface_evaluation_caches_[ordinal];
        auto& destination_cache =
            destination.interface_evaluation_caches_[ordinal];
        if (source_cache.valid && destination_cache.valid &&
            destination_cache.input_key == source_cache.input_key) {
            continue;
        }
        // The load changes hands without what was observed of the one before.
        if (!destination.interface_observation_caches_.empty()) {
            destination.interface_observation_caches_[ordinal].valid = false;
        }
        destination_cache.valid = false;
        if (!source_cache.valid) {
            continue;
        }
        destination_cache.input_key = source_cache.input_key;
        destination_cache.load = source_cache.load;
        destination_cache.valid = true;
    }
}

WheelRailContactForcePlan::WheelRailContactForcePlan(
    const MultibodyModel& model, track_geometry::TrackGeometry line,
    std::unique_ptr<wheel_rail_contact::WheelRailContactRuntimePersonality>
        personality,
    std::shared_ptr<const TrackIrregularityField> track_irregularity,
    std::vector<WheelRailContactCarrierDefinition> carriers,
    std::vector<WheelRailContactInterfaceDefinition> interfaces)
    : model_(&model),
      line_(std::move(line)),
      personality_(std::move(personality)),
      track_irregularity_(std::move(track_irregularity)),
      carrier_definitions_(carriers),
      interface_definitions_(interfaces) {
    if (!model.is_finalized()) {
        throw std::logic_error(
            "WheelRailContactForcePlan requires a finalized multibody model");
    }
    if (personality_ == nullptr) {
        Reject("the runtime personality is null");
    }
    if (carriers.empty()) {
        Reject("at least one contact carrier is required");
    }
    if (interfaces.empty()) {
        Reject("at least one wheel-rail interface is required");
    }

    std::unordered_map<std::string, std::size_t> carrier_ordinal;
    carrier_ordinal.reserve(carriers.size());
    carriers_.reserve(carriers.size());
    for (WheelRailContactCarrierDefinition& carrier : carriers) {
        if (carrier.carrier_name.empty() || carrier.body_name.empty()) {
            Reject("a carrier name and its body name must both be non-empty");
        }
        if (!carrier_ordinal
                 .emplace(carrier.carrier_name, carriers_.size())
                 .second) {
            Reject("more than one carrier is named '" + carrier.carrier_name +
                   "'");
        }
        if (!std::isfinite(carrier.initial_projection_station_meters)) {
            Reject("carrier '" + carrier.carrier_name +
                   "' has a non-finite initial projection station");
        }
        const Eigen::Matrix3d& profile_basis =
            carrier.rotation_body_from_nonspinning_wheel_profile;
        const double orthonormal_residual =
            (profile_basis.transpose() * profile_basis -
             Eigen::Matrix3d::Identity())
                .lpNorm<Eigen::Infinity>();
        if (!profile_basis.allFinite() || orthonormal_residual > 1.0e-12 ||
            std::abs(profile_basis.determinant() - 1.0) > 1.0e-12) {
            Reject("carrier '" + carrier.carrier_name +
                   "' has an invalid non-spinning wheel-profile basis");
        }
        carriers_.push_back(CarrierBinding{
            std::move(carrier.carrier_name),
            model.GetRigidBodyByName(carrier.body_name),
            carrier.initial_projection_station_meters, profile_basis,
            (profile_basis.array() == Eigen::Matrix3d::Identity().array())
                .all()});
    }

    std::unordered_set<std::string> interface_names;
    std::unordered_set<std::string> carrier_side_pairs;
    std::unordered_set<std::string> independent_wheel_joint_names;
    std::vector<bool> carrier_is_used(carriers_.size(), false);
    interfaces_.reserve(interfaces.size());
    for (WheelRailContactInterfaceDefinition& interface : interfaces) {
        if (interface.interface_name.empty()) {
            Reject("an interface name is empty");
        }
        if (!interface_names.insert(interface.interface_name).second) {
            Reject("more than one interface is named '" +
                   interface.interface_name + "'");
        }
        const auto carrier = carrier_ordinal.find(interface.carrier_name);
        if (carrier == carrier_ordinal.end()) {
            Reject("interface '" + interface.interface_name +
                   "' names unknown carrier '" + interface.carrier_name +
                   "'");
        }
        const std::string pair_key =
            interface.carrier_name + "\n" + SideName(interface.side);
        if (!carrier_side_pairs.insert(pair_key).second) {
            Reject("carrier '" + interface.carrier_name +
                   "' has more than one " + SideName(interface.side) +
                   " interface");
        }
        if (interface.wheel_body_name.empty()) {
            Reject("interface '" + interface.interface_name +
                   "' has an empty wheel body name");
        }
        carrier_is_used[carrier->second] = true;
        const multibody_model::RigidBodyHandle wheel_body =
            model.GetRigidBodyByName(interface.wheel_body_name);
        std::optional<InterfaceBinding::IndependentWheelBinding>
            independent_wheel;
        if (!interface.independent_wheel_revolute_joint.has_value()) {
            if (wheel_body != carriers_[carrier->second].body) {
                Reject("interface '" + interface.interface_name +
                       "' names a wheel body different from its projection "
                       "carrier but does not name an independent-wheel "
                       "revolute joint");
            }
        } else {
            if (wheel_body == carriers_[carrier->second].body) {
                Reject("interface '" + interface.interface_name +
                       "' names an independent-wheel revolute joint but its "
                       "wheel body is the projection carrier");
            }
            const std::string& joint_name =
                interface.independent_wheel_revolute_joint->joint_name;
            if (joint_name.empty()) {
                Reject("interface '" + interface.interface_name +
                       "' has an empty independent-wheel revolute joint "
                       "name");
            }
            if (!independent_wheel_joint_names.insert(joint_name).second) {
                Reject("more than one independent-wheel interface names "
                       "revolute joint '" + joint_name + "'");
            }
            const multibody_model::JointHandle joint =
                model.GetJointByName(joint_name);
            const auto position_range = model.GetJointPositionRange(joint);
            const auto velocity_range = model.GetJointVelocityRange(joint);
            if (position_range.size() != 1 || velocity_range.size() != 1) {
                Reject("interface '" + interface.interface_name +
                       "' names independent-wheel joint '" + joint_name +
                       "', which does not own exactly one position and one "
                       "velocity");
            }
            independent_wheel.emplace(
                InterfaceBinding::IndependentWheelBinding{velocity_range});
        }
        interfaces_.push_back(InterfaceBinding{
            std::move(interface.interface_name), carrier->second, wheel_body,
            interface.side, std::move(independent_wheel)});
    }
    for (std::size_t ordinal = 0; ordinal < carriers_.size(); ++ordinal) {
        if (!carrier_is_used[ordinal]) {
            Reject("carrier '" + carriers_[ordinal].name +
                   "' has no wheel-rail interface");
        }
    }
}

int WheelRailContactForcePlan::requested_worker_count() const noexcept {
    return multibody_runtime::internal::EvaluationWorkerCount(
        std::nullopt, personality_->solver().TakesAllWheelsAtOnce() ? 1 : interfaces_.size());
}

const WheelRailContactCarrierDefinition&
WheelRailContactForcePlan::carrier_definition(int index) const {
    if (index < 0 || index >= carrier_count()) {
        Reject("the requested carrier index is out of range");
    }
    return carrier_definitions_[static_cast<std::size_t>(index)];
}

const WheelRailContactInterfaceDefinition&
WheelRailContactForcePlan::interface_definition(int index) const {
    if (index < 0 || index >= interface_count()) {
        Reject("the requested interface index is out of range");
    }
    return interface_definitions_[static_cast<std::size_t>(index)];
}

std::string_view WheelRailContactForcePlan::carrier_name(int index) const {
    if (index < 0 || index >= carrier_count()) {
        Reject("the requested carrier index is out of range");
    }
    return carriers_[static_cast<std::size_t>(index)].name;
}

std::string_view WheelRailContactForcePlan::interface_name(int index) const {
    if (index < 0 || index >= interface_count()) {
        Reject("the requested interface index is out of range");
    }
    return interfaces_[static_cast<std::size_t>(index)].name;
}

double WheelRailContactForcePlan::initial_projection_station_meters(
    int index) const {
    if (index < 0 || index >= carrier_count()) {
        Reject("the requested carrier index is out of range");
    }
    return carriers_[static_cast<std::size_t>(index)]
        .initial_projection_station_meters;
}

std::unique_ptr<WheelRailContactForceWorkspace>
WheelRailContactForcePlan::CreateWorkspace() const {
    return CreateWorkspace(false);
}

std::unique_ptr<WheelRailContactForceWorkspace>
WheelRailContactForcePlan::CreateFiniteDifferenceWorkspace() const {
    return CreateWorkspace(true);
}

std::unique_ptr<WheelRailContactForceWorkspace>
WheelRailContactForcePlan::CreateWorkspace(bool for_finite_differences) const {
    const auto& solver = personality_->solver();
    const bool all_at_once =
        for_finite_differences ? solver.TakesAllWheelsAtOnceForFiniteDifferences()
                               : solver.TakesAllWheelsAtOnce();
    const std::size_t call_count = all_at_once ? 1 : interfaces_.size();
    auto workspace = std::unique_ptr<WheelRailContactForceWorkspace>(
        new WheelRailContactForceWorkspace(this, carriers_.size(),
                                           interfaces_.size(),
                                           interfaces_.size() / call_count));
    workspace->is_for_distinct_finite_difference_method_ =
        for_finite_differences && solver.UsesDistinctFiniteDifferenceMethod();
    workspace->solver_workspaces_.reserve(call_count);
    for (std::size_t call = 0; call < call_count; ++call) {
        workspace->solver_workspaces_.push_back(
            for_finite_differences ? solver.CreateFiniteDifferenceWorkspace()
                                   : solver.CreateWorkspace());
    }
    return workspace;
}

void WheelRailContactForcePlan::EvaluateCarrierProjections(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters) const {
    if (workspace.issuer_ != this) {
        Reject("the workspace belongs to a different contact force plan");
    }
    if (projection_station_hints_meters.size() != carriers_.size()) {
        Reject("the projection-hint span has " +
               std::to_string(projection_station_hints_meters.size()) +
               " entries, but this plan has " +
               std::to_string(carriers_.size()) + " carriers");
    }
    for (double hint : projection_station_hints_meters) {
        if (!std::isfinite(hint)) {
            Reject("a projection-station hint is not finite");
        }
    }

    // Each unique station-reference carrier is evaluated once. This
    // projection-only pass is also the accepted-step history update;
    // velocities, track orientation and contact quantities are intentionally
    // absent from that path.
    for (std::size_t ordinal = 0; ordinal < carriers_.size(); ++ordinal) {
        const CarrierBinding& binding = carriers_[ordinal];
        WheelRailContactForceWorkspace::CarrierScratch& scratch =
            workspace.carriers_[ordinal];
        const auto body_pose = model_->CalcPoseInWorld(context, binding.body);
        scratch.body_origin_in_inertial_meters = body_pose.translation();
        scratch.rotation_inertial_from_body = body_pose.rotation();

        const auto projection = line_.ProjectPointOntoSeededBranch(
            scratch.body_origin_in_inertial_meters,
            projection_station_hints_meters[ordinal]);
        scratch.track_station_meters = projection.track_station_meters();
    }
}

void WheelRailContactForcePlan::CompleteCarrierKinematics(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace) const {
    for (std::size_t ordinal = 0; ordinal < carriers_.size(); ++ordinal) {
        const CarrierBinding& binding = carriers_[ordinal];
        WheelRailContactForceWorkspace::CarrierScratch& scratch =
            workspace.carriers_[ordinal];
        const auto body_velocity =
            model_->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                context, binding.body);
        scratch.body_origin_velocity_in_inertial_meters_per_second =
            body_velocity
                .translational_velocity_at_frame_origin_meters_per_second();
        scratch.body_angular_velocity_in_inertial_radians_per_second =
            body_velocity.angular_velocity_radians_per_second();

        const auto track = line_.EvaluateTrackFrame(scratch.track_station_meters);
        scratch.track_origin_in_inertial_meters =
            track.pose().origin_in_inertial_meters();
        scratch.rotation_inertial_from_track =
            track.pose().rotation_inertial_from_track();
        const Eigen::Matrix3d rotation_track_from_inertial =
            scratch.rotation_inertial_from_track.transpose();
        scratch.body_origin_in_track_meters =
            rotation_track_from_inertial *
            (scratch.body_origin_in_inertial_meters -
             scratch.track_origin_in_inertial_meters);
        scratch.body_origin_velocity_in_track_meters_per_second =
            rotation_track_from_inertial *
            scratch.body_origin_velocity_in_inertial_meters_per_second;
        scratch.body_angular_velocity_in_track_radians_per_second =
            rotation_track_from_inertial *
            scratch.body_angular_velocity_in_inertial_radians_per_second;

        Eigen::Matrix3d rotation_track_from_profile =
            rotation_track_from_inertial * scratch.rotation_inertial_from_body;
        if (!binding.nonspinning_wheel_profile_is_body_frame) {
            rotation_track_from_profile *=
                binding.rotation_body_from_nonspinning_wheel_profile;
        }
        const RollYawPitchAngles angles =
            ResolveRollYawPitch(rotation_track_from_profile);
        scratch.roll_radians = angles.roll_radians;
        scratch.yaw_radians = angles.yaw_radians;

        const Eigen::Vector3d centerline_derivative_in_track =
            rotation_track_from_inertial *
            track.centerline_derivative_in_inertial_meters_per_meter();
        const Eigen::Vector3d track_rotation_rate_in_track =
            rotation_track_from_inertial *
            track.track_frame_rotation_rate_in_inertial_radians_per_meter();
        const Eigen::Vector3d transport =
            track_rotation_rate_in_track.cross(
                scratch.body_origin_in_track_meters);
        const double station_denominator =
            centerline_derivative_in_track.x() + transport.x();
        if (!std::isfinite(station_denominator) ||
            std::abs(station_denominator) < 1.0e-12) {
            throw std::runtime_error(
                "wheel-rail contact force plan: carrier '" + binding.name +
                "' has an unusable station-rate denominator");
        }
        scratch.station_rate_meters_per_second =
            scratch.body_origin_velocity_in_track_meters_per_second.x() /
            station_denominator;

        const Eigen::Vector3d relative_angular_velocity_in_track =
            scratch.body_angular_velocity_in_track_radians_per_second -
            track_rotation_rate_in_track *
                scratch.station_rate_meters_per_second;
        const RollYawPitchRates rates = ResolveRollYawPitchRates(
            relative_angular_velocity_in_track, scratch.roll_radians,
            scratch.yaw_radians);
        scratch.carrier_pitch_rate_radians_per_second =
            rates.pitch_rate_radians_per_second;
        scratch.curvature_radians_per_meter =
            line_.CurvatureRadiansPerMeter(scratch.track_station_meters);

        RequireFinite(scratch.body_origin_in_track_meters,
                      "carrier position in the track frame");
        RequireFinite(scratch.body_origin_velocity_in_track_meters_per_second,
                      "carrier velocity in the track frame");
        if (!std::isfinite(scratch.station_rate_meters_per_second) ||
            !std::isfinite(scratch.roll_radians) ||
            !std::isfinite(scratch.yaw_radians) ||
            !std::isfinite(scratch.carrier_pitch_rate_radians_per_second)) {
            throw std::runtime_error(
                "wheel-rail contact force plan: carrier '" + binding.name +
                "' produced non-finite track kinematics");
        }
    }
}

void WheelRailContactForcePlan::CompleteInterfaceKinematics(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace) const {
    const Eigen::VectorXd& generalized_velocities =
        context.generalized_velocities();
    for (std::size_t ordinal = 0; ordinal < interfaces_.size(); ++ordinal) {
        const InterfaceBinding& binding = interfaces_[ordinal];
        const auto& carrier = workspace.carriers_[binding.carrier_ordinal];
        auto& scratch = workspace.interfaces_[ordinal];

        if (!binding.independent_wheel.has_value()) {
            // Preserve the rigid-wheelset path exactly: no repeated model
            // query and no new floating-point transformation.
            scratch.wheel_body_origin_in_track_meters =
                carrier.body_origin_in_track_meters;
            scratch.wheel_body_origin_velocity_in_track_meters_per_second =
                carrier.body_origin_velocity_in_track_meters_per_second;
            scratch.wheel_body_angular_velocity_in_track_radians_per_second =
                carrier.body_angular_velocity_in_track_radians_per_second;
            scratch.creep_reference_rotation_rate_radians_per_second =
                carrier.carrier_pitch_rate_radians_per_second;
            continue;
        }

        // All multibody reads happen in this serial preparation pass. The
        // independently rotating wheel supplies its own origin velocity and
        // absolute angular velocity; its carrier continues to supply the
        // non-spin profile pose and shared station history.
        const auto wheel_pose =
            model_->CalcPoseInWorld(context, binding.wheel_body);
        const auto wheel_velocity =
            model_->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                context, binding.wheel_body);
        const Eigen::Matrix3d rotation_track_from_inertial =
            carrier.rotation_inertial_from_track.transpose();
        scratch.wheel_body_origin_in_track_meters =
            rotation_track_from_inertial *
            (wheel_pose.translation() -
             carrier.track_origin_in_inertial_meters);
        scratch.wheel_body_origin_velocity_in_track_meters_per_second =
            rotation_track_from_inertial *
            wheel_velocity
                .translational_velocity_at_frame_origin_meters_per_second();
        scratch.wheel_body_angular_velocity_in_track_radians_per_second =
            rotation_track_from_inertial *
            wheel_velocity.angular_velocity_radians_per_second();

        const int joint_velocity_index =
            binding.independent_wheel->velocity_range.start();
        // Carrier pitch already contributes to slip through the full angular velocity.
        scratch.creep_reference_rotation_rate_radians_per_second =
            -generalized_velocities[joint_velocity_index];

        RequireFinite(scratch.wheel_body_origin_in_track_meters,
                      "independent-wheel body origin in the track frame");
        RequireFinite(
            scratch.wheel_body_origin_velocity_in_track_meters_per_second,
            "independent-wheel body velocity in the track frame");
        RequireFinite(
            scratch.wheel_body_angular_velocity_in_track_radians_per_second,
            "independent-wheel body angular velocity in the track frame");
        if (!std::isfinite(scratch.creep_reference_rotation_rate_radians_per_second)) {
            throw std::runtime_error(
                "wheel-rail contact force plan: interface '" +
                binding.name +
                "' produced a non-finite creep reference rotation rate");
        }
    }
}

void WheelRailContactForcePlan::CalcProjectionStationHints(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> current_hints_meters,
    std::span<double> updated_hints_meters) const {
    if (updated_hints_meters.size() != carriers_.size()) {
        Reject("the updated projection-hint span has " +
               std::to_string(updated_hints_meters.size()) +
               " entries, but this plan has " +
               std::to_string(carriers_.size()) + " carriers");
    }
    EvaluateCarrierProjections(context, workspace, current_hints_meters);
    for (std::size_t ordinal = 0; ordinal < carriers_.size(); ++ordinal) {
        updated_hints_meters[ordinal] =
            workspace.carriers_[ordinal].track_station_meters;
    }
}

void WheelRailContactForcePlan::CalcAppliedForces(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters,
    std::span<const double> nominal_rail_offsets_meters,
    std::span<AppliedBodyWrench> body_wrenches) const {
    CalcAppliedForcesImpl(context, workspace,
                          projection_station_hints_meters,
                          nominal_rail_offsets_meters, body_wrenches, {}, {},
                          false);
}

void WheelRailContactForcePlan::CalcAppliedForcesAndObservations(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters,
    std::span<const double> nominal_rail_offsets_meters,
    std::span<AppliedBodyWrench> body_wrenches,
    std::span<WheelRailContactInterfaceObservation> interface_observations,
    std::span<WheelRailContactSolverObservation> solver_observations) const {
    CalcAppliedForcesImpl(context, workspace,
                          projection_station_hints_meters,
                          nominal_rail_offsets_meters, body_wrenches,
                          interface_observations, solver_observations, true);
}

WheelRailContactForceWorkspace::PreparedInterface
WheelRailContactForcePlan::PrepareInterface(
    const WheelRailContactForceWorkspace& workspace, std::size_t ordinal,
    double nominal_rail_offset_meters) const {
    const InterfaceBinding& interface = interfaces_[ordinal];
    const auto& carrier = workspace.carriers_[interface.carrier_ordinal];
    const auto& wheel = workspace.interfaces_[ordinal];
    wheel_rail_contact::WheelRailPoseConstants nominal_constants =
        personality_->pose_constants(interface.side);
    nominal_constants.rail_vertical_datum_meters = nominal_rail_offset_meters;

    // First estimate the profile station from the yaw at the carrier.
    const auto* shared_field = IrregularityOnLineAt(
        line_, track_irregularity_.get(), carrier.track_station_meters);
    const double alignment = shared_field ? wheel_rail_contact::RailAlignmentSlope(
        *shared_field, interface.side, carrier.track_station_meters) : 0.0;
    const double effective_yaw = carrier.yaw_radians - std::atan(alignment);
    const double sigma = nominal_constants.wheel_lateral_datum_meters;
    const double longitudinal_offset =
        -std::sin(effective_yaw) * sigma;
    const double lateral_at_profile =
        carrier.body_origin_in_track_meters.y() +
        std::cos(effective_yaw) * sigma;
    const double effective_denominator =
        1.0 - carrier.curvature_radians_per_meter * lateral_at_profile;
    if (!std::isfinite(effective_denominator) ||
        std::abs(effective_denominator) < 1.0e-12) {
        throw std::runtime_error(
            "wheel-rail contact force plan: interface '" +
            interface.name +
            "' has an unusable effective-station denominator");
    }
    double effective_station =
        carrier.track_station_meters + longitudinal_offset / effective_denominator;
    const Eigen::Matrix3d rotation_track_from_inertial =
        carrier.rotation_inertial_from_track.transpose();
    const Eigen::Matrix3d rotation_track_from_profile =
        RotationAboutX(carrier.roll_radians) *
        RotationAboutZ(carrier.yaw_radians);

    const Eigen::Vector3d& wheel_body_origin_in_track =
        wheel.wheel_body_origin_in_track_meters;
    const Eigen::Vector3d& wheel_body_velocity_in_track =
        wheel.wheel_body_origin_velocity_in_track_meters_per_second;
    const Eigen::Vector3d& wheel_angular_velocity_in_track =
        wheel.wheel_body_angular_velocity_in_track_radians_per_second;
    const Eigen::Vector3d axle = rotation_track_from_profile.col(1);
    WheelProfileRigidMotion wheel_motion;
    wheel_motion.origin_track_meters = carrier.body_origin_in_track_meters + sigma * axle;
    wheel_motion.rotation_track_from_profile = rotation_track_from_profile;
    wheel_motion.origin_velocity_track_meters_per_second =
        wheel_body_velocity_in_track +
        wheel_angular_velocity_in_track.cross(
            wheel_motion.origin_track_meters - wheel_body_origin_in_track);
    wheel_motion.angular_velocity_track_radians_per_second =
        wheel_angular_velocity_in_track;
    wheel_motion.station_rate_meters_per_second = carrier.station_rate_meters_per_second;
    wheel_motion.creep_reference_rotation_rate_radians_per_second =
        wheel.creep_reference_rotation_rate_radians_per_second;

    RailProfileFrame rail_frame;
    Eigen::Vector3d center_in_rail;
    // RPRM and WPM lie in one transverse section. Project the centre of
    // the rolling circle onto the *excited* rail tangent. Re-evaluate the
    // section at each station, including its heading, cant and excitation.
    const auto place_section = [&](double station) {
        const auto track = line_.EvaluateTrackFrame(station);
        const auto* field = IrregularityOnLineAt(line_, track_irregularity_.get(), station);
        const auto section = wheel_rail_contact::PlaceRailSectionAtStation(
            nominal_constants, interface.side, field, station);
        const Eigen::Matrix3d local =
            rotation_track_from_inertial * track.pose().rotation_inertial_from_track();
        rail_frame.origin_track_meters = rotation_track_from_inertial *
            (track.pose().origin_in_inertial_meters() - carrier.track_origin_in_inertial_meters) +
            local * section.OffsetInTrack();
        rail_frame.rotation_track_from_profile = section.RotationIn(local);
        center_in_rail = rail_frame.rotation_track_from_profile.transpose() *
                         (wheel_motion.origin_track_meters - rail_frame.origin_track_meters);
    };
    place_section(effective_station);
    if (personality_->rail_profile_origin_mode() == RailProfileOriginMode::kProfileCoordinate) {
        // Secant iteration, initially using the same station scale as above.
        constexpr double kSectionToleranceMeters = 1e-10;
        constexpr int kMaxCorrections = 8;
        double scale = effective_denominator;
        for (int step = 0; std::abs(center_in_rail.x()) > kSectionToleranceMeters; ++step) {
            const double next = effective_station + center_in_rail.x() / scale;
            if (step == kMaxCorrections || !std::isfinite(next) || next == effective_station) {
                throw std::runtime_error("wheel-rail contact force plan: interface '" +
                                         interface.name + "' cannot locate the rail section");
            }
            const double distance = center_in_rail.x();
            place_section(next);
            scale = (distance - center_in_rail.x()) / (next - effective_station);
            effective_station = next;
        }
    }

    RequireFinite(wheel_motion.origin_track_meters,
                  "wheel profile origin");
    RequireFinite(wheel_motion.rotation_track_from_profile,
                  "wheel profile rotation");
    RequireFinite(wheel_motion.origin_velocity_track_meters_per_second,
                  "wheel profile origin velocity");
    RequireFinite(
        wheel_motion.angular_velocity_track_radians_per_second,
        "wheel angular velocity");
    RequireFinite(rail_frame.origin_track_meters, "rail profile origin");
    RequireFinite(rail_frame.rotation_track_from_profile,
                  "rail profile rotation");

    WheelRailContactForceWorkspace::PreparedInterface prepared;
    prepared.input.pose = BuildContactPoseScalars(
        center_in_rail, rail_frame.rotation_track_from_profile.transpose() * axle,
        nominal_constants.nominal_rolling_radius_meters);
    prepared.input.rail_frame = rail_frame;
    prepared.input.wheel = wheel_motion;
    prepared.effective_station_meters = effective_station;
    prepared.wheel_body_origin_in_track_meters = wheel_body_origin_in_track;
    return prepared;
}

void WheelRailContactForcePlan::SolvePrepared(
    WheelRailContactForceWorkspace& workspace, std::size_t first,
    std::size_t last,
    std::span<const WheelRailContactSolverObservation> asked) const {
    std::size_t task_count = 0;
    for (std::size_t ordinal = first; ordinal < last; ++ordinal) {
        WheelRailContactForceWorkspace::InterfaceEvaluationCache& cache =
            workspace.interface_evaluation_caches_[ordinal];
        const WheelRailContactInput& input = workspace.prepared_[ordinal].input;
        const std::array<std::uint64_t, 36> input_key =
            MakeContactInputKey(input);
        bool current = cache.valid && cache.input_key == input_key;
        if (!asked.empty()) {
            // The cached solution serves only where it was observed as far as
            // is asked now.
            auto& observed = workspace.interface_observation_caches_[ordinal];
            const bool detail_wanted = asked[ordinal].solver.detail_wanted;
            current = current && observed.valid &&
                      (!detail_wanted || observed.observation.detail != nullptr);
            if (!current) {
                observed.valid = false;
                observed.observation.detail_wanted = detail_wanted;
                observed.observation.patch_values.clear();
                observed.observation.detail.reset();
                workspace.solver_observations_[first + task_count] =
                    &observed.observation;
            }
        } else if (!current &&
                   !workspace.interface_observation_caches_.empty()) {
            // A new load comes without an observation.
            workspace.interface_observation_caches_[ordinal].valid = false;
        }
        if (current) {
            continue;
        }
        cache.valid = false;
        cache.input_key = input_key;
        workspace.solver_tasks_[first + task_count++] = {
            interfaces_[ordinal].side, &input, &cache.load};
    }
    if (task_count == 0) {
        return;
    }
    const auto tasks =
        std::span(workspace.solver_tasks_).subspan(first, task_count);
    auto& solver_workspace =
        *workspace.solver_workspaces_[first /
                                      workspace.interfaces_per_solver_call_];
    if (asked.empty()) {
        personality_->solver().Evaluate(tasks, solver_workspace);
    } else {
        personality_->solver().EvaluateAndObserve(
            tasks,
            std::span(workspace.solver_observations_)
                .subspan(first, task_count),
            solver_workspace);
    }
    for (std::size_t ordinal = first; ordinal < last; ++ordinal) {
        workspace.interface_evaluation_caches_[ordinal].valid = true;
        if (!asked.empty()) {
            workspace.interface_observation_caches_[ordinal].valid = true;
        }
    }
}

void WheelRailContactForcePlan::CalcAppliedForcesImpl(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters,
    std::span<const double> nominal_rail_offsets_meters,
    std::span<AppliedBodyWrench> body_wrenches,
    std::span<WheelRailContactInterfaceObservation> interface_observations,
    std::span<WheelRailContactSolverObservation> solver_observations,
    bool publish_observations) const {
    if (body_wrenches.size() != interfaces_.size()) {
        Reject("the output span has " + std::to_string(body_wrenches.size()) +
               " entries, but this plan has " +
               std::to_string(interfaces_.size()) + " interfaces");
    }
    if (publish_observations &&
        interface_observations.size() != interfaces_.size()) {
        Reject("the interface-observation span has " +
               std::to_string(interface_observations.size()) +
               " entries, but this plan has " +
               std::to_string(interfaces_.size()) + " interfaces");
    }
    if (nominal_rail_offsets_meters.size() != interfaces_.size()) {
        Reject("the nominal-rail-offset span has " +
               std::to_string(nominal_rail_offsets_meters.size()) +
               " entries, but this plan has " +
               std::to_string(interfaces_.size()) + " interfaces");
    }
    if (!solver_observations.empty()) {
        if (solver_observations.size() != interfaces_.size()) {
            Reject("the solver-observation span has " +
                   std::to_string(solver_observations.size()) +
                   " entries, but this plan has " +
                   std::to_string(interfaces_.size()) + " interfaces");
        }
        if (workspace.interface_observation_caches_.empty()) {
            workspace.interface_observation_caches_.resize(interfaces_.size());
            workspace.solver_observations_.resize(interfaces_.size());
        }
    }
    EvaluateCarrierProjections(context, workspace,
                               projection_station_hints_meters);
    CompleteCarrierKinematics(context, workspace);
    CompleteInterfaceKinematics(context, workspace);

    // Resolve this immutable handle before the OpenMP region. No multibody
    // model or context query is permitted while independent interfaces run.
    const multibody_model::FrameHandle world_frame = model_->world_frame();

    const auto transport_interface = [&](std::size_t ordinal) {
        const InterfaceBinding& interface = interfaces_[ordinal];
        const auto& carrier = workspace.carriers_[interface.carrier_ordinal];
        const WheelRailContactForceWorkspace::PreparedInterface& prepared =
            workspace.prepared_[ordinal];
        const Eigen::Vector3d& wheel_body_origin_in_track =
            prepared.wheel_body_origin_in_track_meters;
        const WheelContactLoad& load =
            workspace.interface_evaluation_caches_[ordinal].load;
        SpatialWrench accumulated_in_track;
        WheelRailContactInterfaceObservation* observation = nullptr;
        if (publish_observations) {
            auto& pending =
                workspace.pending_interface_observations_[ordinal];
            pending = {};
            pending.contact_patch_count = load.patch_count;
            pending.rail_profile_reference_marker_track_station_meters =
                prepared.effective_station_meters;
            observation = &pending;
        }
        for (std::size_t slot = 0; slot < load.patch_count; ++slot) {
            const wheel_rail_contact::ContactPatchLoad& patch =
                load.patches[slot];
            const auto& wheel_wrench = patch.rail_on_wheel;
            const Eigen::Vector3d& contact_point = patch.point_meters;
            RequireFinite(contact_point, "contact point");
            RequireFinite(wheel_wrench.force_newtons, "contact force");
            RequireFinite(wheel_wrench.moment_newton_meters,
                          "contact moment");
            const SpatialWrench at_body_origin =
                wheel_rail_contact::TransportWrench(
                    wheel_wrench, contact_point,
                    wheel_body_origin_in_track);
            accumulated_in_track.force_newtons +=
                at_body_origin.force_newtons;
            accumulated_in_track.moment_newton_meters +=
                at_body_origin.moment_newton_meters;
            if (publish_observations) {
                observation
                    ->total_force_on_wheel_in_carrier_track_frame_newtons +=
                    wheel_wrench.force_newtons;
                observation->normal_force_newtons +=
                    patch.normal_force_newtons;
                WheelRailContactPatchObservation& patch_observation =
                    observation->patches[slot];
                patch_observation
                    .contact_point_in_carrier_track_frame_meters =
                    contact_point;
                patch_observation
                    .force_on_wheel_in_carrier_track_frame_newtons =
                    wheel_wrench.force_newtons;
                patch_observation.normal_force_newtons =
                    patch.normal_force_newtons;
                patch_observation
                    .longitudinal_force_on_wheel_in_contact_frame_newtons =
                    patch.longitudinal_force_newtons;
                patch_observation
                    .lateral_force_on_wheel_in_contact_frame_newtons =
                    patch.lateral_force_newtons;
                patch_observation.longitudinal_creepage =
                    patch.longitudinal_creepage;
                patch_observation.lateral_creepage = patch.lateral_creepage;
                patch_observation.contact_frame_angle_radians =
                    patch.contact_frame_angle_radians;
            }
        }
        if (publish_observations) {
            observation->vertical_support_force_on_wheel_newtons =
                -observation
                     ->total_force_on_wheel_in_carrier_track_frame_newtons.z();
        }
        const SpatialWrench accumulated_in_inertial =
            wheel_rail_contact::RotateWrench(
                accumulated_in_track,
                carrier.rotation_inertial_from_track);
        RequireFinite(accumulated_in_inertial.force_newtons,
                      "aggregated contact force");
        RequireFinite(accumulated_in_inertial.moment_newton_meters,
                      "aggregated contact moment");
        workspace.pending_wrenches_[ordinal] = AppliedBodyWrench{
            interface.wheel_body, Eigen::Vector3d::Zero(),
            world_frame,
            accumulated_in_inertial.moment_newton_meters,
            accumulated_in_inertial.force_newtons};
    };
    // One solver call: its interfaces are placed, solved and transported.
    const auto evaluate_call = [&](std::size_t call) {
        const std::size_t first = call * workspace.interfaces_per_solver_call_;
        const std::size_t last = first + workspace.interfaces_per_solver_call_;
        for (std::size_t ordinal = first; ordinal < last; ++ordinal) {
            workspace.prepared_[ordinal] = PrepareInterface(
                workspace, ordinal, nominal_rail_offsets_meters[ordinal]);
        }
        SolvePrepared(workspace, first, last, solver_observations);
        for (std::size_t ordinal = first; ordinal < last; ++ordinal) {
            transport_interface(ordinal);
        }
    };

    const std::size_t call_count = workspace.solver_workspaces_.size();
    const int worker_count =
        multibody_runtime::internal::EvaluationWorkerCount(workspace.core_count_, call_count);
    if (worker_count == 1) {
        workspace.peak_worker_count_ = std::max(workspace.peak_worker_count_, 1);
        // Preserve the true serial path for one-thread qualification runs and
        // avoid paying for an OpenMP team when there is no parallel work.
        for (std::size_t call = 0; call < call_count; ++call) {
            evaluate_call(call);
        }
    } else {
        std::fill(workspace.pending_failures_.begin(),
                  workspace.pending_failures_.end(), nullptr);
#pragma omp parallel for schedule(static) num_threads(worker_count)
        for (std::ptrdiff_t signed_call = 0;
             signed_call < static_cast<std::ptrdiff_t>(call_count);
             ++signed_call) {
            const std::size_t call = static_cast<std::size_t>(signed_call);
            if (call == 0) {
                workspace.peak_worker_count_ =
                    std::max(workspace.peak_worker_count_, omp_get_num_threads());
            }
            try {
                evaluate_call(call);
            } catch (...) {
                // C++ exceptions cannot cross an OpenMP structured block.
                // Each worker writes only the fixed slot of its call; after
                // the implicit barrier the caller rethrows the lowest call
                // and publishes no partial batch.
                workspace.pending_failures_[call] = std::current_exception();
            }
        }
        for (const std::exception_ptr& failure :
             workspace.pending_failures_) {
            if (failure != nullptr) {
                std::rethrow_exception(failure);
            }
        }
    }

    std::copy(workspace.pending_wrenches_.begin(),
              workspace.pending_wrenches_.end(), body_wrenches.begin());
    if (publish_observations) {
        std::copy(workspace.pending_interface_observations_.begin(),
                  workspace.pending_interface_observations_.end(),
                  interface_observations.begin());
    }
    for (std::size_t ordinal = 0; ordinal < solver_observations.size();
         ++ordinal) {
        const WheelContactLoad& load =
            workspace.interface_evaluation_caches_[ordinal].load;
        const wheel_rail_contact::WheelContactObservation& observed =
            workspace.interface_observation_caches_[ordinal].observation;
        WheelRailContactSolverObservation& given = solver_observations[ordinal];
        for (std::size_t slot = 0; slot < load.patch_count; ++slot) {
            given.patch_moment_on_wheel_in_carrier_track_frame_newton_meters
                [slot] = load.patches[slot].rail_on_wheel.moment_newton_meters;
        }
        given.solver.patch_values = observed.patch_values;
        given.solver.detail =
            given.solver.detail_wanted ? observed.detail : nullptr;
    }
}

namespace {

// SIMPACK: "The nominal rail offset is limited to +/- 2 mm."
constexpr double kNominalRailOffsetLimitMeters = 2.0e-3;
// The contact force jumps numerically, so the support closest to a target may
// still miss it: by up to 2.13e-6 of the target as measured where one patch is
// in contact.
constexpr double kAdmittedSupportMiss = 1.0e-5;

}  // namespace

std::vector<double> WheelRailContactForcePlan::CalcNominalRailOffsets(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters,
    std::span<const double> target_vertical_support_forces_newtons) const {
    if (target_vertical_support_forces_newtons.size() != interfaces_.size()) {
        Reject("the target-support span has " +
               std::to_string(target_vertical_support_forces_newtons.size()) +
               " entries, but this plan has " +
               std::to_string(interfaces_.size()) + " interfaces");
    }
    EvaluateCarrierProjections(context, workspace,
                               projection_station_hints_meters);
    CompleteCarrierKinematics(context, workspace);
    CompleteInterfaceKinematics(context, workspace);

    std::vector<double> offsets(interfaces_.size());
    for (std::size_t ordinal = 0; ordinal < interfaces_.size(); ++ordinal) {
        const double target = target_vertical_support_forces_newtons[ordinal];
        // What the contact carries beyond the target with the rail at an offset.
        const auto excess = [&](double offset) {
            workspace.prepared_[ordinal] =
                PrepareInterface(workspace, ordinal, offset);
            SolvePrepared(workspace, ordinal, ordinal + 1, {});
            const WheelContactLoad& load =
                workspace.interface_evaluation_caches_[ordinal].load;
            Eigen::Vector3d force = Eigen::Vector3d::Zero();
            for (std::size_t slot = 0; slot < load.patch_count; ++slot) {
                force += load.patches[slot].rail_on_wheel.force_newtons;
            }
            return -force.z() - target;
        };
        // A higher rail, at a more negative offset, carries more.
        double high = -kNominalRailOffsetLimitMeters;
        double low = kNominalRailOffsetLimitMeters;
        const double at_high = excess(high);
        const double at_low = excess(low);
        if (!(at_high >= 0.0 && at_low <= 0.0)) {
            throw std::runtime_error(std::format(
                "wheel-rail interface '{}': within +/-2 mm the nominal rail offset "
                "gives supports from {} N to {} N, which do not reach the target "
                "of {} N",
                interfaces_[ordinal].name, at_low + target, at_high + target,
                target));
        }
        double best = std::abs(at_high) <= std::abs(at_low) ? high : low;
        double best_miss = std::min(std::abs(at_high), std::abs(at_low));
        // Regula falsi with the Illinois modification: when one end is kept
        // twice, its residual is halved, for choosing the next point only.
        double weight_high = at_high;
        double weight_low = at_low;
        int last_replaced = 0;  // -1 for the high end, +1 for the low end
        while (best_miss != 0.0) {
            double next = (high * weight_low - low * weight_high) /
                          (weight_low - weight_high);
            if (!(next > high && next < low)) next = high + 0.5 * (low - high);
            if (!(next > high && next < low)) break;
            const double at_next = excess(next);
            if (std::abs(at_next) < best_miss) {
                best = next;
                best_miss = std::abs(at_next);
            }
            if (at_next > 0.0) {
                high = next;
                weight_high = at_next;
                if (last_replaced == -1) weight_low *= 0.5;
                last_replaced = -1;
            } else {
                low = next;
                weight_low = at_next;
                if (last_replaced == 1) weight_high *= 0.5;
                last_replaced = 1;
            }
        }
        if (best_miss > kAdmittedSupportMiss * target) {
            throw std::runtime_error(std::format(
                "wheel-rail interface '{}': the support closest to the target of "
                "{} N misses it by {} N",
                interfaces_[ordinal].name, target, best_miss));
        }
        offsets[ordinal] = best;
    }
    return offsets;
}

std::vector<double> WheelRailContactForcePlan::CalcEffectiveRollingRadii(
    const MultibodyEvaluationContext& context,
    WheelRailContactForceWorkspace& workspace,
    std::span<const double> projection_station_hints_meters,
    std::span<const double> nominal_rail_offsets_meters) const {
    if (nominal_rail_offsets_meters.size() != interfaces_.size()) {
        Reject("the nominal-rail-offset span has " +
               std::to_string(nominal_rail_offsets_meters.size()) +
               " entries, but this plan has " +
               std::to_string(interfaces_.size()) + " interfaces");
    }
    EvaluateCarrierProjections(context, workspace,
                               projection_station_hints_meters);
    CompleteCarrierKinematics(context, workspace);
    CompleteInterfaceKinematics(context, workspace);

    std::vector<double> radii(interfaces_.size());
    for (std::size_t ordinal = 0; ordinal < interfaces_.size(); ++ordinal) {
        radii[ordinal] = personality_->solver().CalcEffectiveRollingRadius(
            interfaces_[ordinal].side,
            PrepareInterface(workspace, ordinal,
                             nominal_rail_offsets_meters[ordinal])
                .input,
            *workspace.solver_workspaces_[
                ordinal / workspace.interfaces_per_solver_call_]);
    }
    return radii;
}

}  // namespace orvd::forces
