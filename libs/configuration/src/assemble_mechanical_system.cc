#include "orvd/configuration/assemble_mechanical_system.h"

#include <algorithm>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "record_validation_error.h"
#include "resolved_startup_state_invariants.h"
#include "track_initial_pose.h"
#include "vehicle_instance_assembly.h"

namespace orvd::configuration {
namespace {

template <typename Row>
void AppendInitialRecords(const std::vector<Row>& source, std::string Row::* name,
                          std::vector<Row>& destination) {
    for (auto record : source) {
        record.*name = SolverObjectName(std::move(record.*name));
        destination.push_back(std::move(record));
    }
}

std::optional<track_geometry::TrackGeometry> BuildLine(const MechanicalAssemblyInput& input) {
    std::optional<track_geometry::TrackGeometry> line;
    if (input.track)
        line.emplace(BuildTrackGeometry(input.track->geometry));
    return line;
}

std::unordered_map<std::string, const FreeBodyStartupState*> IndexTrackBodies(
    const MechanicalAssemblyInput& input) {
    std::unordered_map<std::string, const FreeBodyStartupState*> track_bodies;
    for (const auto& block : input.blocks) {
        for (const auto& state : block.free_bodies) {
            if (const auto* body = std::get_if<FreeBodyStartupState>(&state))
                track_bodies.emplace(body->body_name, body);
        }
    }
    return track_bodies;
}

}  // namespace

std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalModel(
    const MechanicalAssemblyInput& input) {
    return internal::VehicleInstanceAssembler::BuildMechanicalSystem(input, BuildLine(input),
                                                                     IndexTrackBodies(input));
}

MechanicalInitialState PlaceMechanicalInitialState(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line,
    std::vector<ResolvedBodyPlacement>& body_placements) {
    MechanicalInitialState initial;
    for (const auto& block : input.blocks) {
        for (const auto& state : block.free_bodies) {
            if (const auto* world = std::get_if<WorldBodyInitialState>(&state)) {
                auto& pose = initial.free_bodies.emplace_back(*world).world_pose;
                pose.body_name = SolverObjectName(std::move(pose.body_name));
            } else {
                const auto& body = std::get<FreeBodyStartupState>(state);
                if (!line)
                    throw internal::RecordValidationError(
                        typeid(body), body.body_name,
                        "free body '" + body.body_name +
                            "' uses track coordinates but the root has no track", "reference_frame");
                const auto name = SolverObjectName(body.body_name);
                body_placements.push_back({name, body.track_station_meters});
                initial.free_bodies.push_back(internal::PlaceBodyOnTrack(
                    {name, internal::TrackPositionOf(body), body.rotation_local_track_from_body},
                    *line,
                    body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second,
                    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second));
            }
        }
        AppendInitialRecords(block.revolute_joints, &RevoluteJointStartupState::joint_name,
                             initial.revolute_joints);
        AppendInitialRecords(block.ball_rpy_joints, &BallRpyJointStartupState::joint_name,
                             initial.ball_rpy_joints);
        AppendInitialRecords(block.prismatic_joints, &PrismaticJointInitialState::joint_name,
                             initial.prismatic_joints);
        AppendInitialRecords(block.series_spring_viscous_dampers,
                             &SeriesSpringViscousDamperForceState::element_name,
                             initial.series_spring_viscous_dampers);
        AppendInitialRecords(block.point_to_point_series_spring_bilinear_dampers,
                             &PointToPointSeriesSpringBilinearDamperForceState::element_name,
                             initial.point_to_point_series_spring_bilinear_dampers);
        AppendInitialRecords(block.tyre_lateral_forces, &TyreLateralForceInitialState::tyre_name,
                             initial.tyre_lateral_forces);
        AppendInitialRecords(block.translational_spring_dampers,
                             &TranslationalSpringDamperNominalForce::element_name,
                             initial.translational_spring_dampers);
        AppendInitialRecords(block.point_to_point_hysteretic_springs,
                             &PointToPointHystereticSpringNominalForce::element_name,
                             initial.point_to_point_hysteretic_springs);
    }

    return initial;
}

namespace {

// Writes the velocities and internal forces of `context` into the records, and its
// positions as well when asked to.
void RecordInitial(const AssembledVehicleSystem& assembled,
                   const system_assembly::SystemRuntimeContext& context,
                   const track_geometry::TrackGeometry* line, MechanicalAssemblyInput& input,
                   bool positions) {
    const auto& model = assembled.model();
    const auto& system = assembled.system();
    const int first_velocity = model.num_generalized_positions();
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(context, state);

    const auto state_of_body = [&](const std::string& address) {
        const auto body = model.GetRigidBodyByName(SolverObjectName(address));
        const int q = model.GetFreeBodyPositionRange(body).start();
        const int v = first_velocity + model.GetFreeBodyVelocityRange(body).start();
        const auto rotation =
            Eigen::Quaterniond(state[q], state[q + 1], state[q + 2], state[q + 3]).normalized();
        return WorldBodyInitialState{{address, state.segment<3>(q + 4), rotation},
                                     state.segment<3>(v + 3),
                                     rotation.conjugate() * state.segment<3>(v)};
    };
    const auto position_of = [&](const std::string& address) {
        return model.GetJointPositionRange(model.GetJointByName(SolverObjectName(address))).start();
    };
    const auto velocity_of = [&](const std::string& address) {
        return first_velocity +
               model.GetJointVelocityRange(model.GetJointByName(SolverObjectName(address))).start();
    };
    const auto record_forces = [&](const VehicleDefinition& mechanics,
                                   MechanicalAssemblyBlock& block) {
        const auto force_of = [&](auto element) {
            return state[system.series_spring_damper_force_state_range(element).start()];
        };
        for (const auto& element : mechanics.series_spring_viscous_dampers)
            block.series_spring_viscous_dampers.push_back(
                {element.name, force_of(system.GetSeriesSpringViscousDamperIndexByName(
                                   SolverObjectName(element.name)))});
        for (const auto& element : mechanics.point_to_point_series_spring_bilinear_dampers)
            block.point_to_point_series_spring_bilinear_dampers.push_back(
                {element.name, force_of(system.GetPointToPointSeriesSpringBilinearDamperIndexByName(
                                   SolverObjectName(element.name)))});
        for (const auto& tyre : mechanics.tyre_road_contacts)
            block.tyre_lateral_forces.push_back(
                {tyre.name,
                 context.tyre_lateral_forces()[assembled.tyre_road_contact_force_plan()->tyre_index(
                     SolverObjectName(tyre.name))]});
    };

    for (auto& block : input.blocks) {
        for (auto& placed : block.free_bodies) {
            if (auto* in_world = std::get_if<WorldBodyInitialState>(&placed)) {
                const auto found = state_of_body(in_world->world_pose.body_name);
                if (positions) {
                    *in_world = found;
                } else {
                    in_world->origin_velocity_in_world_meters_per_second =
                        found.origin_velocity_in_world_meters_per_second;
                    in_world->angular_velocity_in_body_radians_per_second =
                        found.angular_velocity_in_body_radians_per_second;
                }
            } else {
                auto& on_track = std::get<FreeBodyStartupState>(placed);
                if (positions)
                    internal::RecordBodyOnTrack(state_of_body(on_track.body_name), *line, on_track);
                else
                    internal::RecordBodyMotionOnTrack(state_of_body(on_track.body_name), *line,
                                                      on_track);
            }
        }
        for (auto& joint : block.revolute_joints) {
            if (positions) joint.position_radians = state[position_of(joint.joint_name)];
            joint.angular_rate_radians_per_second = state[velocity_of(joint.joint_name)];
        }
        for (auto& joint : block.ball_rpy_joints) {
            if (positions)
                joint.roll_pitch_yaw_angles_radians =
                    state.segment<3>(position_of(joint.joint_name));
            joint.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second =
                state.segment<3>(velocity_of(joint.joint_name));
        }
        for (auto& joint : block.prismatic_joints) {
            if (positions) joint.displacement_meters = state[position_of(joint.joint_name)];
            joint.linear_rate_meters_per_second = state[velocity_of(joint.joint_name)];
        }
        block.series_spring_viscous_dampers.clear();
        block.point_to_point_series_spring_bilinear_dampers.clear();
        block.tyre_lateral_forces.clear();
        record_forces(block.mechanics, block);
    }
    // Any block can hold the records of the connections.
    if (!input.blocks.empty()) record_forces(input.connections, input.blocks.front());
}

}  // namespace

void RecordInitialState(const AssembledVehicleSystem& assembled,
                        const system_assembly::SystemRuntimeContext& context,
                        const track_geometry::TrackGeometry* line, MechanicalAssemblyInput& input) {
    RecordInitial(assembled, context, line, input, true);
}

void RecordInitialMotion(const AssembledVehicleSystem& assembled,
                         const system_assembly::SystemRuntimeContext& context,
                         const track_geometry::TrackGeometry* line, MechanicalAssemblyInput& input) {
    RecordInitial(assembled, context, line, input, false);
}

std::string CoordinateOwnerAddress(const MechanicalAssemblyInput& input,
                                   const multibody_model::MultibodyModel& model,
                                   const multibody_model::MechanicalCoordinateBlock& coordinates) {
    std::string address;
    const auto search = [&](const auto& objects, std::string_view solver_name) {
        for (const auto& object : objects)
            if (SolverObjectName(object.name) == solver_name) address = object.name;
    };
    for (const auto& block : input.blocks) {
        if (const auto* body = std::get_if<multibody_model::RigidBodyHandle>(&coordinates.owner)) {
            search(block.mechanics.rigid_bodies, model.GetRigidBodyName(*body));
        } else {
            const auto joint =
                model.GetJointName(std::get<multibody_model::JointHandle>(coordinates.owner));
            search(block.mechanics.revolute_joints, joint);
            search(block.mechanics.ball_rpy_joints, joint);
            search(block.mechanics.prismatic_joints, joint);
        }
    }
    return address;
}

void RequireNominalForces(const MechanicalAssemblyInput& input) {
    const auto require = [&](auto elements, auto records) {
        std::vector<std::string> declared, stated;
        for (const auto& block : input.blocks) {
            for (const auto& element : block.mechanics.*elements) declared.push_back(element.name);
            for (const auto& nominal : block.*records) stated.push_back(nominal.element_name);
        }
        for (const auto& element : input.connections.*elements) declared.push_back(element.name);
        internal::RequireMatchingInitialNames(stated, declared, "nominal force");
    };
    require(&VehicleDefinition::translational_spring_dampers,
            &MechanicalAssemblyBlock::translational_spring_dampers);
    require(&VehicleDefinition::point_to_point_hysteretic_springs,
            &MechanicalAssemblyBlock::point_to_point_hysteretic_springs);
}

std::vector<ResolvedWheelPairPlacement> ResolveWheelPairPlacements(
    const MechanicalAssemblyInput& input) {
    const auto track_bodies = IndexTrackBodies(input);
    std::vector<std::string> carriers, stated_loads;
    for (const auto& block : input.blocks) {
        if (block.contact)
            for (const auto& carrier : block.contact->carriers) carriers.push_back(carrier.body_name);
        for (const auto& target : block.wheel_pair_target_support_forces)
            stated_loads.push_back(target.station_reference_body_name);
    }
    internal::RequireMatchingInitialNames(stated_loads, carriers,
                                          "wheel-pair target support force");
    std::vector<ResolvedWheelPairPlacement> wheel_pairs;
    for (const auto& block : input.blocks) {
        for (const auto& target : block.wheel_pair_target_support_forces) {
            const auto& body = target.station_reference_body_name;
            internal::RequireWheelPairTargetSupport(target, "target loads for '" + body + "'");
            wheel_pairs.push_back(
                {SolverObjectName(body), track_bodies.at(body)->track_station_meters,
                 target.left_support_force_newtons, target.right_support_force_newtons});
        }
    }
    return wheel_pairs;
}

void CalibrateNominalRailOffsets(const AssembledVehicleSystem& assembled,
                                 system_assembly::SystemRuntimeContext& context,
                                 std::span<const ResolvedWheelPairPlacement> wheel_pairs) {
    const auto* plan = assembled.wheel_rail_contact_force_plan();
    if (plan == nullptr) return;
    std::vector<double> targets;
    for (int i = 0; i < plan->interface_count(); ++i) {
        const auto& interface = plan->interface_definition(i);
        const forces::WheelRailContactCarrierDefinition* carrier = nullptr;
        for (int c = 0; c < plan->carrier_count(); ++c)
            if (plan->carrier_definition(c).carrier_name == interface.carrier_name)
                carrier = &plan->carrier_definition(c);
        const auto pair = std::ranges::find_if(wheel_pairs, [&](const auto& placed) {
            return SolverObjectName(placed.station_reference_body_name) == carrier->body_name;
        });
        if (pair == wheel_pairs.end())
            throw std::invalid_argument("wheel-rail interface '" + interface.interface_name +
                                        "' has no target load");
        targets.push_back(interface.side == wheel_rail_contact::WheelSide::kLeft
                              ? pair->left_support_force_newtons
                              : pair->right_support_force_newtons);
    }
    assembled.system().CalibrateNominalRailOffsets(context, targets);
}

AssembledMechanicalSystem AssembleMechanicalSystem(const MechanicalAssemblyInput& input) {
    auto line = BuildLine(input);
    std::vector<ResolvedBodyPlacement> body_placements;
    auto initial = PlaceMechanicalInitialState(input, line ? &*line : nullptr, body_placements);
    const auto track_bodies = IndexTrackBodies(input);
    auto system = internal::VehicleInstanceAssembler::BuildMechanicalSystem(
        input, std::move(line), track_bodies);
    // The state vector covers joint and internal force coordinates. Preloads and
    // wheel loads live outside it, but each declared element needs its own value.
    RequireNominalForces(input);
    for (const auto& block : input.blocks)
        if (block.contact)
            for (const auto& carrier : block.contact->carriers)
                internal::RequireForwardContactCarrier(*track_bodies.at(carrier.body_name));
    auto wheel_pairs = ResolveWheelPairPlacements(input);
    auto context = initial.MakeInitialRuntimeContext(*system);
    std::optional<StartOnConstraints> start;
    if (const auto* constraints = system->constraints()) {
        const auto component = system->system().GetMultibodyComponentView(
            *context, system->system().multibody_component());
        auto& workspace = *component.constraint_workspace();
        const auto positions = constraints->AssemblePositions(component.context(), workspace);
        // No velocity gives way to the others: those stated have to agree.
        start = {positions, constraints->AssembleVelocities({}, component.context(), workspace)};
    }
    CalibrateNominalRailOffsets(*system, *context, wheel_pairs);
    return {std::move(system), std::move(context), std::move(body_placements),
            std::move(wheel_pairs), std::move(start)};
}

}  // namespace orvd::configuration
