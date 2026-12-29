#include "orvd/configuration/assemble_mechanical_system.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <tuple>
#include <type_traits>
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
        for (const auto& element : mechanics.force_elements.series_spring_viscous_dampers)
            block.series_spring_viscous_dampers.push_back(
                {element.name, force_of(system.GetSeriesSpringViscousDamperIndexByName(
                                   SolverObjectName(element.name)))});
        for (const auto& element :
             mechanics.force_elements.point_to_point_series_spring_bilinear_dampers)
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
            for (const auto& element : block.mechanics.force_elements.*elements)
                declared.push_back(element.name);
            for (const auto& nominal : block.*records) stated.push_back(nominal.element_name);
        }
        for (const auto& element : input.connections.force_elements.*elements)
            declared.push_back(element.name);
        internal::RequireMatchingInitialNames(stated, declared, "nominal force");
    };
    require(&VehicleForceElementDefinitions::translational_spring_dampers,
            &MechanicalAssemblyBlock::translational_spring_dampers);
    require(&VehicleForceElementDefinitions::point_to_point_hysteretic_springs,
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

namespace {

// The velocities that an initial record states: of a body those of its origin and its spin.
auto StatedVelocities(WorldBodyInitialState& body) {
    return std::tie(body.origin_velocity_in_world_meters_per_second,
                    body.angular_velocity_in_body_radians_per_second);
}
auto StatedVelocities(FreeBodyStartupState& body) {
    return std::tie(
        body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second,
        body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second);
}
auto StatedVelocities(RevoluteJointStartupState& joint) {
    return std::tie(joint.angular_rate_radians_per_second);
}
auto StatedVelocities(BallRpyJointStartupState& joint) {
    return std::tie(
        joint.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second);
}
auto StatedVelocities(PrismaticJointInitialState& joint) {
    return std::tie(joint.linear_rate_meters_per_second);
}

// By how much a stated number changed: with its sign, or the length of the change of a vector, or
// the angle from one rotation to the other.
double ChangeOf(double from, double to) { return to - from; }
double ChangeOf(const Eigen::Vector3d& from, const Eigen::Vector3d& to) {
    return (to - from).norm();
}
double ChangeOf(const Eigen::Quaterniond& from, const Eigen::Quaterniond& to) {
    const Eigen::Quaterniond turn = from.conjugate() * to;
    return 2.0 * std::atan2(turn.vec().norm(), std::abs(turn.w()));
}

// Every initial record of a body or joint in `first` with the one in `second`, which states the
// same bodies and joints in the same order.
template <typename Visit>
void VisitInitialRecordPairs(MechanicalAssemblyInput& first, MechanicalAssemblyInput& second,
                             const Visit& visit) {
    for (std::size_t block = 0; block < first.blocks.size(); ++block) {
        auto& from = first.blocks[block];
        auto& to = second.blocks[block];
        for (std::size_t i = 0; i < from.free_bodies.size(); ++i)
            std::visit(
                [&]<typename Body>(Body& body) { visit(body, std::get<Body>(to.free_bodies[i])); },
                from.free_bodies[i]);
        for (std::size_t i = 0; i < from.revolute_joints.size(); ++i)
            visit(from.revolute_joints[i], to.revolute_joints[i]);
        for (std::size_t i = 0; i < from.ball_rpy_joints.size(); ++i)
            visit(from.ball_rpy_joints[i], to.ball_rpy_joints[i]);
        for (std::size_t i = 0; i < from.prismatic_joints.size(); ++i)
            visit(from.prismatic_joints[i], to.prismatic_joints[i]);
    }
}

std::vector<StartChange> ListStartChanges(MechanicalAssemblyInput& stated,
                                          MechanicalAssemblyInput& closed) {
    using enum multibody_model::MechanicalCoordinateKind;
    std::vector<StartChange> changes;
    // A body has its place with the velocity of its origin, and its orientation with its spin.
    const auto add_body = [&](const std::string& name, auto& from, auto& to, double moved,
                              double turned) {
        const auto [origin_from, spin_from] = StatedVelocities(from);
        const auto [origin_to, spin_to] = StatedVelocities(to);
        changes.push_back({name, kFreeTranslation, moved, ChangeOf(origin_from, origin_to)});
        changes.push_back({name, kFreeQuaternion, turned, ChangeOf(spin_from, spin_to)});
    };
    const auto add_joint = [&](auto kind, auto& from, auto& to, double moved) {
        changes.push_back({to.joint_name, kind, moved,
                           ChangeOf(std::get<0>(StatedVelocities(from)),
                                    std::get<0>(StatedVelocities(to)))});
    };
    const auto place_on_track = [](const FreeBodyStartupState& body) {
        return Eigen::Vector3d(body.track_station_meters,
                               body.lateral_offset_in_local_track_frame_meters,
                               body.vertical_offset_in_local_track_frame_meters);
    };
    VisitInitialRecordPairs(stated, closed, [&]<typename Record>(Record& from, Record& to) {
        if constexpr (std::is_same_v<Record, WorldBodyInitialState>) {
            const auto& was = from.world_pose;
            const auto& is = to.world_pose;
            add_body(is.body_name, from, to, ChangeOf(was.position_meters, is.position_meters),
                     ChangeOf(was.rotation_reference_from_body, is.rotation_reference_from_body));
        } else if constexpr (std::is_same_v<Record, FreeBodyStartupState>) {
            add_body(to.body_name, from, to, ChangeOf(place_on_track(from), place_on_track(to)),
                     ChangeOf(from.rotation_local_track_from_body,
                              to.rotation_local_track_from_body));
        } else if constexpr (std::is_same_v<Record, RevoluteJointStartupState>) {
            add_joint(kRevolute, from, to, ChangeOf(from.position_radians, to.position_radians));
        } else if constexpr (std::is_same_v<Record, BallRpyJointStartupState>) {
            add_joint(kBallRpy, from, to,
                      ChangeOf(from.roll_pitch_yaw_angles_radians,
                               to.roll_pitch_yaw_angles_radians));
        } else {
            add_joint(kPrismatic, from, to,
                      ChangeOf(from.displacement_meters, to.displacement_meters));
        }
    });
    return changes;
}

// A start on the constraints of a system: its context, how far the stated start was from it, and
// the input with the positions found in its initial records and the velocities as it states them.
struct StartFoundOnConstraints {
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
    StartOnConstraints stated;
    MechanicalAssemblyInput at_closed_positions;
};

// Closes the positions that the input states and then fits the velocities that it states, at the
// closed positions: a velocity is the numbers of its record, in the frame the record states them
// in, whichever way its body has come to point. The followers give way as far as it takes, all
// others to rounding alone.
StartFoundOnConstraints FindStartOnConstraints(
    const AssembledVehicleSystem& system, const track_geometry::TrackGeometry* track,
    MechanicalAssemblyInput input,
    std::span<const multibody_constraints::CoordinateOwner> followers) {
    const auto& constraints = *system.constraints();
    // One context for the positions and one for the velocities, each made from the records.
    const auto assemble = [&](const auto& close) {
        std::vector<ResolvedBodyPlacement> placements;
        auto context = PlaceMechanicalInitialState(input, track, placements)
                           .MakeInitialRuntimeContext(system);
        const auto component = system.system().GetMultibodyComponentView(
            *context, system.system().multibody_component());
        auto correction = close(component.context(), *component.constraint_workspace());
        return std::pair{std::move(correction), std::move(context)};
    };
    MechanicalAssemblyInput stated = input;
    const auto [positions, closed_positions] = assemble([&](auto& context, auto& workspace) {
        return constraints.AssemblePositions(followers, context, workspace);
    });
    RecordInitialState(system, *closed_positions, track, input);
    VisitInitialRecordPairs(stated, input, [](auto& from, auto& to) {
        StatedVelocities(to) = StatedVelocities(from);
    });
    auto [velocities, context] = assemble([&](auto& context, auto& workspace) {
        const auto closed = system.system().GetMultibodyComponentView(
            *closed_positions, system.system().multibody_component());
        workspace.ShareStartFrom(*closed.constraint_workspace());
        return constraints.AssembleVelocities(followers, context, workspace);
    });
    return {std::move(context), {positions, velocities}, std::move(input)};
}

}  // namespace

ClosedStart CloseStartOnConstraints(MechanicalAssemblyInput input, const HeldAtStart& held) {
    using enum multibody_model::MechanicalCoordinateKind;
    const auto line = BuildLine(input);
    const auto* track = line ? &*line : nullptr;
    const auto system = AssembleMechanicalModel(input);
    const auto* constraints = system->constraints();
    if (!constraints) throw std::invalid_argument("the model has no constraints to close");
    RequireNominalForces(input);

    const auto& model = system->model();
    std::vector<multibody_constraints::CoordinateOwner> followers;
    std::vector<const std::string*> found;
    for (const auto& block : model.coordinate_blocks()) {
        const bool is_body = block.kind == kFreeQuaternion || block.kind == kFreeTranslation;
        const auto& names = is_body ? held.free_bodies : held.joints;
        const auto name = std::ranges::find(names, CoordinateOwnerAddress(input, model, block));
        if (name != names.end())
            found.push_back(&*name);
        else if (!std::ranges::contains(followers, block.owner))
            followers.push_back(block.owner);
    }
    for (const auto* names : {&held.free_bodies, &held.joints})
        for (const auto& name : *names)
            if (!std::ranges::contains(found, &name))
                throw std::invalid_argument(std::format(
                    "'{}' is no {} of this model", name,
                    names == &held.joints ? "joint that moves" : "body that moves freely"));

    MechanicalAssemblyInput stated = input;
    auto [context, start, closed] =
        FindStartOnConstraints(*system, track, std::move(input), followers);
    RecordInitialMotion(*system, *context, track, closed);
    // A velocity that fits as it is stated comes back from the model with its last digits
    // rounded, where its frame is not the model's. It stays as it is stated.
    VisitInitialRecordPairs(stated, closed, [](auto& from, auto& to) {
        constexpr double kRounding = 1e-12;
        const auto keep = [](const auto& was, auto& is) {
            if (std::abs(ChangeOf(was, is)) <= kRounding) is = was;
        };
        std::apply(
            [&](const auto&... was) {
                std::apply([&](auto&... is) { (keep(was, is), ...); }, StatedVelocities(to));
            },
            StatedVelocities(from));
    });
    auto changes = ListStartChanges(stated, closed);
    return {std::move(closed), start, std::move(changes)};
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
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
    std::optional<StartOnConstraints> start;
    if (system->constraints()) {
        // Nothing gives way to the others by more than rounding: what is stated has to agree.
        const auto track = BuildLine(input);
        auto found = FindStartOnConstraints(*system, track ? &*track : nullptr, input, {});
        context = std::move(found.context);
        start = found.stated;
    } else {
        context = initial.MakeInitialRuntimeContext(*system);
    }
    CalibrateNominalRailOffsets(*system, *context, wheel_pairs);
    return {std::move(system), std::move(context), std::move(body_placements),
            std::move(wheel_pairs), std::move(start)};
}

}  // namespace orvd::configuration
