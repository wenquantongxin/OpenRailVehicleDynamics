#include "orvd/configuration/assemble_resolved_initial_context.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/mechanical_initial_state.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "record_validation_error.h"
#include "resolved_startup_state_invariants.h"
#include "track_initial_pose.h"
#include "vehicle_instance_assembly.h"

namespace orvd::configuration {
namespace {

using multibody_model::MultibodyModel;
using system_assembly::SystemRuntimeContext;

// The three track coordinates in the same order as a project's position vector.
constexpr auto kTrackPositionMembers =
    std::to_array({&FreeBodyStartupState::track_station_meters,
                   &FreeBodyStartupState::lateral_offset_in_local_track_frame_meters,
                   &FreeBodyStartupState::vertical_offset_in_local_track_frame_meters});

std::string Describe(double value) { return std::to_string(value); }

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("resolved start-up assembly: " + detail);
}

}  // namespace

void internal::RequireMatchingInitialNames(const std::vector<std::string>& stated,
                                           const std::vector<std::string>& expected,
                                           const std::string& what) {
    std::unordered_set<std::string> missing(expected.begin(), expected.end());
    for (const auto& name : stated) {
        if (!missing.erase(name))
            Reject("unexpected or repeated " + what + " for '" + name + "'");
    }
    for (const auto& name : expected) {
        if (missing.contains(name))
            Reject("the record states no " + what + " for '" + name + "'");
    }
}

namespace {

// One block of the whole-model coordinate vectors, claimed by one element.
struct ClaimedRange {
    int start{0};
    int size{0};
    std::string owner;
};

// Every coordinate must have exactly one initial value.
void RequireExactCover(std::vector<ClaimedRange> claims, int total,
                       const std::string& what, const auto& owner_at) {
    std::sort(claims.begin(), claims.end(),
              [](const ClaimedRange& left, const ClaimedRange& right) {
                  return left.start < right.start;
              });
    int next = 0;
    for (const ClaimedRange& claim : claims) {
        if (claim.size == 0) {
            continue;
        }
        if (claim.start < next) {
            Reject("'" + claim.owner + "' claims " + what + " from index " +
                   std::to_string(claim.start) +
                   ", which another element already claims");
        }
        if (claim.start > next) break;
        next = claim.start + claim.size;
    }
    if (next != total) {
        Reject("no start-up state for '" + std::string(owner_at(next)) + "' at " +
               what + " index " + std::to_string(next));
    }
}

}  // namespace

Eigen::Vector3d internal::TrackPositionOf(const FreeBodyStartupState& body) {
    Eigen::Vector3d position;
    for (int i = 0; i < 3; ++i) {
        position[i] = body.*kTrackPositionMembers[i];
    }
    return position;
}

void internal::SetTrackPosition(FreeBodyStartupState& body, const Eigen::Vector3d& position) {
    for (int i = 0; i < 3; ++i) {
        body.*kTrackPositionMembers[i] = position[i];
    }
}

void internal::RequireForwardContactCarrier(const FreeBodyStartupState& body) {
    const auto& velocity =
        body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second;
    if (velocity.x() <= 0.0) {
        throw RecordValidationError(typeid(body), body.body_name,
            "resolved start-up assembly: contact carrier body '" + body.body_name +
            "' requires positive initial longitudinal velocity",
            "body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second");
    }
}

WorldBodyInitialState internal::PlaceBodyOnTrack(
    const FreeBodyInitialPose& pose, const track_geometry::TrackGeometry& line,
    const Eigen::Vector3d& origin_velocity_in_track, const Eigen::Vector3d& angular_velocity_in_body) {
    const auto& position = pose.position_meters;
    const auto frame = line.EvaluateTrackFrame(position.x()).pose();
    const auto& rotation = frame.rotation_inertial_from_track();
    FreeBodyInitialPose world_pose{
        pose.body_name,
        frame.origin_in_inertial_meters() +
            rotation * Eigen::Vector3d(0, position.y(), position.z()),
        Eigen::Quaterniond(rotation) * pose.rotation_reference_from_body};
    // Both velocities are inertial. Express the linear velocity in world axes at this
    // station; no transport term of the track frame enters.
    return {std::move(world_pose), rotation * origin_velocity_in_track, angular_velocity_in_body};
}

void internal::RecordBodyOnTrack(const WorldBodyInitialState& state,
                                 const track_geometry::TrackGeometry& line,
                                 FreeBodyStartupState& body) {
    const Eigen::Vector3d& position = state.world_pose.position_meters;
    double station = line.ProjectPointOntoSeededBranch(position, body.track_station_meters)
                         .track_station_meters();
    // The projection stops within about 1e-10 m of its root. What that leaves
    // along the track would be lost, and stiff elements would feel it: one more
    // Newton step.
    const auto near = line.EvaluateTrackFrame(station);
    const Eigen::Vector3d tangent = near.pose().rotation_inertial_from_track().col(0);
    const Eigen::Vector3d from_line = position - near.pose().origin_in_inertial_meters();
    station += tangent.dot(from_line) /
               tangent.dot(near.centerline_derivative_in_inertial_meters_per_meter() +
                           near.track_frame_rotation_rate_in_inertial_radians_per_meter().cross(
                               from_line));

    const auto track = line.EvaluateTrackFrame(station).pose();
    const Eigen::Matrix3d track_from_world = track.rotation_inertial_from_track().transpose();
    const Eigen::Vector3d offset =
        track_from_world * (position - track.origin_in_inertial_meters());
    SetTrackPosition(body, {station, offset.y(), offset.z()});
    body.rotation_local_track_from_body =
        Eigen::Quaterniond(track_from_world) * state.world_pose.rotation_reference_from_body;
    RecordBodyMotionOnTrack(state, line, body);
}

void internal::RecordBodyMotionOnTrack(const WorldBodyInitialState& state,
                                       const track_geometry::TrackGeometry& line,
                                       FreeBodyStartupState& body) {
    const Eigen::Matrix3d track_from_world = line.EvaluateTrackFrame(body.track_station_meters)
                                                 .pose()
                                                 .rotation_inertial_from_track()
                                                 .transpose();
    body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second =
        track_from_world * state.origin_velocity_in_world_meters_per_second;
    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second =
        state.angular_velocity_in_body_radians_per_second;
}

internal::InitialBodyStations internal::IndexInitialBodyStations(const ResolvedStartupState& startup) {
    InitialBodyStations stations;
    for (const auto& body : startup.free_body_startup_states) {
        stations.emplace(body.body_name, body.track_station_meters);
    }
    return stations;
}

ResolvedInitialContext::ResolvedInitialContext(
    std::unique_ptr<SystemRuntimeContext> context,
    std::vector<ResolvedWheelPairPlacement> wheel_pair_placements,
    std::vector<ResolvedBodyPlacement> body_placements,
    StartupWheelRailBinding wheel_rail_binding, std::string load_condition_identifier)
    : context_(std::move(context)),
      wheel_pair_placements_(std::move(wheel_pair_placements)),
      body_placements_(std::move(body_placements)),
      wheel_rail_binding_(std::move(wheel_rail_binding)),
      load_condition_identifier_(std::move(load_condition_identifier)) {}

ResolvedInitialContext::ResolvedInitialContext(
    ResolvedInitialContext&&) noexcept = default;
ResolvedInitialContext& ResolvedInitialContext::operator=(
    ResolvedInitialContext&&) noexcept = default;
ResolvedInitialContext::~ResolvedInitialContext() = default;

ResolvedInitialContext internal::VehicleInstanceAssembler::AssembleInitialContext(
    const AssembledVehicleSystem& system, const ResolvedStartupState& startup_state,
    const track_geometry::TrackGeometry& line, const InitialBodyStations& stations_by_body) {
    const auto* contact_plan = system.wheel_rail_contact_force_plan();
    if (contact_plan != nullptr && &line != &contact_plan->track_geometry()) {
        Reject("a contact-enabled system already owns the line used by its wheel-rail force plan");
    }
    const MultibodyModel& model = system.model();
    // The record states one vehicle identity, checked against the first instance's.
    const VehicleBinding& binding = system.instance_bindings().front().binding;
    if (startup_state.vehicle_binding.vehicle_name != binding.vehicle_name) {
        Reject("the record was resolved for vehicle '" +
               startup_state.vehicle_binding.vehicle_name +
               "', but this system was assembled from '" + binding.vehicle_name + "'");
    }
    if (startup_state.vehicle_binding.mechanical_definition_identifier !=
        binding.mechanical_definition_identifier) {
        Reject("the record was resolved for mechanical definition '" +
               startup_state.vehicle_binding.mechanical_definition_identifier +
               "', but this system was assembled from '" +
               binding.mechanical_definition_identifier +
               "'; identifier equality is what binds a resolved state to a "
               "mechanical definition, and keeping the identifier current is "
               "the caller's responsibility");
    }
    const Eigen::Vector3d expected_gravity(
        0.0, 0.0, startup_state.gravitational_acceleration_meters_per_second_squared);
    if (model.gravity_vector() != expected_gravity) {
        Reject("the record was resolved under gravity " +
               Describe(startup_state.gravitational_acceleration_meters_per_second_squared) +
               " m/s^2 along +z, but this system was assembled with (" +
               Describe(model.gravity_vector().x()) + ", " +
               Describe(model.gravity_vector().y()) + ", " +
               Describe(model.gravity_vector().z()) +
               ") m/s^2; every preload, every target wheel load and the rail "
               "offset that produces them follow from that value, so this is "
               "compared exactly rather than within a tolerance");
    }

    const auto require_names = [&](const auto& records, auto name, auto binding_names,
                                   const char* family) {
        std::vector<std::string> stated, expected;
        for (const auto& record : records) {
            stated.push_back(record.*name);
        }
        for (const auto& instance : system.instance_bindings()) {
            const auto& names = instance.binding.*binding_names;
            expected.insert(expected.end(), names.begin(), names.end());
        }
        RequireMatchingInitialNames(stated, expected, family);
    };
    require_names(startup_state.wheel_pair_target_support_forces,
                  &WheelPairTargetSupportForces::station_reference_body_name,
                  &VehicleBinding::wheel_pair_station_reference_body_names,
                  "wheel-pair target support force");
    require_names(startup_state.free_body_startup_states, &FreeBodyStartupState::body_name,
                  &VehicleBinding::free_body_names, "free-body start-up state");
    require_names(startup_state.revolute_joint_startup_states, &RevoluteJointStartupState::joint_name,
                  &VehicleBinding::revolute_joint_names, "revolute-joint start-up state");
    require_names(startup_state.ball_rpy_joint_startup_states, &BallRpyJointStartupState::joint_name,
                  &VehicleBinding::ball_rpy_joint_names, "Ball-RPY-joint start-up state");
    require_names(startup_state.series_spring_viscous_damper_force_states,
                  &SeriesSpringViscousDamperForceState::element_name,
                  &VehicleBinding::series_spring_viscous_damper_names, "series force state");
    require_names(startup_state.point_to_point_series_spring_bilinear_damper_force_states,
                  &PointToPointSeriesSpringBilinearDamperForceState::element_name,
                  &VehicleBinding::point_to_point_series_spring_bilinear_damper_names,
                  "point-to-point series force state");
    require_names(startup_state.translational_spring_damper_nominal_forces,
                  &TranslationalSpringDamperNominalForce::element_name,
                  &VehicleBinding::translational_spring_damper_names, "nominal force");
    if (system.force_plan().point_to_point_hysteretic_spring_count() != 0) {
        Reject("a resolved start-up state cannot state the nominal force of point-to-point "
               "hysteretic spring '" +
               std::string(system.force_plan().point_to_point_hysteretic_spring_name(0)) + "'");
    }

    std::unordered_set<std::string_view> contact_carrier_bodies;
    std::vector<double> projection_station_hints;
    if (contact_plan != nullptr) {
        for (int i = 0; i < contact_plan->carrier_count(); ++i) {
            const auto& body = contact_plan->carrier_definition(i).body_name;
            contact_carrier_bodies.insert(body);
            projection_station_hints.push_back(stations_by_body.at(body));
        }
    }

    MechanicalInitialState mechanical{
        .free_bodies = {},
        .revolute_joints = startup_state.revolute_joint_startup_states,
        .ball_rpy_joints = startup_state.ball_rpy_joint_startup_states,
        .prismatic_joints = {},
        .series_spring_viscous_dampers = startup_state.series_spring_viscous_damper_force_states,
        .point_to_point_series_spring_bilinear_dampers =
            startup_state.point_to_point_series_spring_bilinear_damper_force_states,
        .translational_spring_dampers = startup_state.translational_spring_damper_nominal_forces};
    for (const auto& body : startup_state.free_body_startup_states) {
        const auto& velocity =
            body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second;
        if (contact_carrier_bodies.contains(body.body_name))
            RequireForwardContactCarrier(body);
        mechanical.free_bodies.push_back(PlaceBodyOnTrack(
            {body.body_name, TrackPositionOf(body), body.rotation_local_track_from_body},
            line, velocity,
            body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second));
    }
    // The placements and target loads belong to this initialized context.
    std::vector<ResolvedWheelPairPlacement> placements;
    placements.reserve(startup_state.wheel_pair_target_support_forces.size());
    for (const WheelPairTargetSupportForces& forces :
         startup_state.wheel_pair_target_support_forces) {
        placements.push_back(ResolvedWheelPairPlacement{
            forces.station_reference_body_name,
            stations_by_body.at(forces.station_reference_body_name),
            forces.left_support_force_newtons, forces.right_support_force_newtons});
    }
    auto context = mechanical.MakeInitialRuntimeContext(system, projection_station_hints);
    CalibrateNominalRailOffsets(system, *context, placements);

    std::vector<ResolvedBodyPlacement> body_placements;
    body_placements.reserve(startup_state.free_body_startup_states.size());
    for (const auto& body : startup_state.free_body_startup_states) {
        body_placements.push_back({body.body_name, body.track_station_meters});
    }
    return ResolvedInitialContext(
        std::move(context), std::move(placements), std::move(body_placements),
        startup_state.wheel_rail_binding, startup_state.load_condition_identifier);
}

InitialPositions MechanicalInitialState::PositionsInWorld() const {
    InitialPositions positions;
    for (const auto& body : free_bodies) {
        positions.free_bodies.push_back(body.world_pose);
    }
    for (const auto& joint : revolute_joints) {
        positions.revolute_joints.push_back({joint.joint_name, joint.position_radians});
    }
    for (const auto& joint : ball_rpy_joints) {
        positions.ball_rpy_joints.push_back(
            {joint.joint_name, joint.roll_pitch_yaw_angles_radians});
    }
    for (const auto& joint : prismatic_joints) {
        positions.prismatic_joints.push_back({joint.joint_name, joint.displacement_meters});
    }
    return positions;
}

namespace {

// The positions and velocities that the records state, every coordinate once.
Eigen::VectorXd CalcInitialCoordinates(const MechanicalInitialState& initial,
                                       const MultibodyModel& model) {
    const int position_count = model.num_generalized_positions();
    const int velocity_count = model.num_generalized_velocities();
    Eigen::VectorXd coordinates(position_count + velocity_count);
    std::vector<ClaimedRange> position_claims, velocity_claims;
    const auto claim_coordinates = [&](const std::string& name, const auto& positions,
                                       const auto& velocities) {
        position_claims.push_back({positions.start(), positions.size(), name});
        velocity_claims.push_back({velocities.start(), velocities.size(), name});
    };

    for (const auto& body : initial.free_bodies) {
        const auto& pose = body.world_pose;
        const auto handle = model.GetRigidBodyByName(pose.body_name);
        if (!model.IsFreeBody(handle)) {
            Reject("'" + pose.body_name +
                   "' has a free-body start-up state, but this model does not "
                   "declare it free; its coordinates belong to the joints that relate it");
        }
        const auto velocities = model.GetFreeBodyVelocityRange(handle);
        claim_coordinates(pose.body_name, model.GetFreeBodyPositionRange(handle), velocities);
        const int start = position_count + velocities.start();
        coordinates.segment<3>(start) =
            pose.rotation_reference_from_body * body.angular_velocity_in_body_radians_per_second;
        coordinates.segment<3>(start + 3) = body.origin_velocity_in_world_meters_per_second;
    }

    using multibody_model::JointType;
    const auto claim_joint = [&](const std::string& name, JointType type, const char* kind) {
        const auto handle = model.GetJointByName(name);
        if (model.GetJointType(handle) != type) {
            Reject("the " + std::string(kind) + " start-up state names '" + name +
                   "', which is not a " + kind + " joint");
        }
        const auto positions = model.GetJointPositionRange(handle);
        const auto velocities = model.GetJointVelocityRange(handle);
        claim_coordinates(name, positions, velocities);
        return position_count + velocities.start();
    };
    for (const auto& joint : initial.revolute_joints) {
        const int start = claim_joint(joint.joint_name, JointType::kRevolute, "revolute");
        coordinates[start] = joint.angular_rate_radians_per_second;
    }
    for (const auto& joint : initial.ball_rpy_joints) {
        const int start = claim_joint(joint.joint_name, JointType::kBallRpy, "Ball-RPY");
        coordinates.segment<3>(start) =
            joint.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second;
    }
    for (const auto& joint : initial.prismatic_joints) {
        const int start = claim_joint(joint.joint_name, JointType::kPrismatic, "prismatic");
        coordinates[start] = joint.linear_rate_meters_per_second;
    }

    using multibody_model::MechanicalCoordinateBlock;
    const auto coordinate_owner = [&](auto member, int index) {
        const auto blocks = model.coordinate_blocks();
        const auto block = std::ranges::find_if(blocks, [&](const auto& candidate) {
            const auto range = candidate.*member;
            return range.start() <= index && index < range.start() + range.size();
        });
        if (const auto* body = std::get_if<multibody_model::RigidBodyHandle>(&block->owner))
            return model.GetRigidBodyName(*body);
        return model.GetJointName(std::get<multibody_model::JointHandle>(block->owner));
    };
    RequireExactCover(position_claims, position_count, "generalized position", [&](int i) {
        return coordinate_owner(&MechanicalCoordinateBlock::positions, i);
    });
    RequireExactCover(velocity_claims, velocity_count, "generalized velocity", [&](int i) {
        return coordinate_owner(&MechanicalCoordinateBlock::velocities, i);
    });
    CalcInitialGeneralizedPositions(model, initial.PositionsInWorld(),
                                    coordinates.head(position_count));
    return coordinates;
}

void SetNominalForces(const MechanicalInitialState& initial,
                      const system_assembly::SystemInstance& system,
                      SystemRuntimeContext& context) {
    for (const TranslationalSpringDamperNominalForce& element : initial.translational_spring_dampers)
        system.SetNominalForce(
            context, system.GetTranslationalSpringDamperIndexByName(element.element_name),
            element.force_on_reference_end_in_reference_frame_newtons);
    for (const PointToPointHystereticSpringNominalForce& element :
         initial.point_to_point_hysteretic_springs)
        system.SetNominalForce(
            context, system.GetPointToPointHystereticSpringIndexByName(element.element_name),
            element.axial_force_newtons);
}

}  // namespace

Eigen::VectorXd MechanicalInitialState::GeneralizedVelocities(
    const multibody_model::MultibodyModel& model) const {
    return CalcInitialCoordinates(*this, model).tail(model.num_generalized_velocities());
}

std::unique_ptr<SystemRuntimeContext> MechanicalInitialState::MakeRuntimeContextAtRest(
    const AssembledVehicleSystem& system) const {
    const auto& instance = system.system();
    const int position_count = system.model().num_generalized_positions();
    Eigen::VectorXd continuous_state = Eigen::VectorXd::Zero(instance.continuous_state_size());
    continuous_state.head(position_count) =
        CalcInitialCoordinates(*this, system.model()).head(position_count);
    auto context = instance.CreateDefaultRuntimeContext(0.0);
    instance.SetContinuousState(*context, continuous_state);
    SetNominalForces(*this, instance, *context);
    return context;
}

std::unique_ptr<SystemRuntimeContext> MechanicalInitialState::MakeInitialRuntimeContext(
    const AssembledVehicleSystem& system, std::span<const double> projection_station_hints_meters) const {
    const auto& instance = system.system();
    Eigen::VectorXd continuous_state = Eigen::VectorXd::Zero(instance.continuous_state_size());
    const Eigen::VectorXd coordinates = CalcInitialCoordinates(*this, system.model());
    continuous_state.head(coordinates.size()) = coordinates;

    const auto series_range = instance.series_spring_damper_force_state_range();
    std::vector<ClaimedRange> force_state_claims;
    const auto place_series_force = [&](const auto& element, auto index) {
        const auto range = instance.series_spring_damper_force_state_range(index);
        force_state_claims.push_back(
            {range.start() - series_range.start(), range.size(), element.element_name});
        continuous_state[range.start()] = element.reference_end_axial_force_newtons;
    };
    for (const auto& element : series_spring_viscous_dampers) {
        place_series_force(element,
                           instance.GetSeriesSpringViscousDamperIndexByName(element.element_name));
    }
    for (const auto& element : point_to_point_series_spring_bilinear_dampers) {
        place_series_force(element, instance.GetPointToPointSeriesSpringBilinearDamperIndexByName(
                                        element.element_name));
    }
    // Each family must be covered exactly, with nothing claimed twice
    // and nothing left at a default.
    RequireExactCover(force_state_claims, series_range.size(),
                      "series force state", [&](int i) { return system.force_plan().series_force_name(i); });

    const auto tyre_range = instance.tyre_lateral_force_state_range();
    const auto* tyres = system.tyre_road_contact_force_plan();
    std::vector<ClaimedRange> tyre_claims;
    for (const auto& state : tyre_lateral_forces) {
        if (!tyres) Reject("no tyre road contact named '" + state.tyre_name + "'");
        const int ordinal = tyres->tyre_index(state.tyre_name);
        tyre_claims.push_back({ordinal, 1, state.tyre_name});
        continuous_state[tyre_range.start() + ordinal] = state.lateral_force_newtons;
    }
    RequireExactCover(tyre_claims, tyre_range.size(), "tyre lateral force state",
                      [&](int i) { return tyres->tyre_name(i); });

    std::unique_ptr<SystemRuntimeContext> context = instance.CreateDefaultRuntimeContext(0.0);
    if (projection_station_hints_meters.empty()) {
        instance.SetTimeAndContinuousState(*context, 0.0, continuous_state);
    } else {
        instance.SetTimeContinuousStateAndWheelRailProjectionHints(
            *context, 0.0, continuous_state, projection_station_hints_meters);
    }
    SetNominalForces(*this, instance, *context);
    return context;
}

ResolvedInitialContext AssembleResolvedInitialContext(
    const AssembledVehicleSystem& system, const ResolvedStartupState& startup_state,
    const track_geometry::TrackGeometry& line) {
    internal::RequireResolvedStartupStateInvariants(startup_state, "resolved start-up state");
    const auto stations = internal::IndexInitialBodyStations(startup_state);
    return internal::VehicleInstanceAssembler::AssembleInitialContext(system, startup_state, line,
                                                                      stations);
}

ResolvedInitialContext AssembleResolvedInitialContext(
    const AssembledVehicleSystem& system,
    const ResolvedStartupState& startup_state) {
    const forces::WheelRailContactForcePlan* contact_plan =
        system.wheel_rail_contact_force_plan();
    if (contact_plan == nullptr) {
        Reject("the assembled system has no wheel-rail contact plan and thus "
               "owns no line to place this start-up state on");
    }
    return AssembleResolvedInitialContext(system, startup_state, contact_plan->track_geometry());
}

}  // namespace orvd::configuration
