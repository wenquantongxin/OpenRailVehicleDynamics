#include "orvd/configuration/assembled_vehicle_system.h"

#include <algorithm>
#include <concepts>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/system_assembly/system_assembly_description.h"
#include "orvd/track_geometry/track_inertial_frame.h"
#include "record_validation_error.h"
#include "vehicle_definition_invariants.h"
#include "vehicle_definition_validation.h"
#include "vehicle_instance_assembly.h"
#include "wheel_rail_contact_personality_assembly.h"

namespace orvd::configuration {
namespace {

VehicleBinding CaptureBinding(const VehicleDefinition& vehicle,
                              const internal::SolverName& qualified) {
    VehicleBinding binding;
    binding.vehicle_name = vehicle.vehicle_name;
    binding.mechanical_definition_identifier =
        vehicle.mechanical_definition_identifier;
    for (const auto& body : vehicle.rigid_bodies) {
        if (body.moves_freely_in_world) {
            binding.free_body_names.push_back(qualified(body.name));
        }
    }
    binding.wheel_pair_station_reference_body_names =
        vehicle.mechanical_track_station_layout
            .wheel_pair_station_reference_body_names;
    for (auto& name : binding.wheel_pair_station_reference_body_names) {
        name = qualified(name);
    }

    // Revolute and Ball-RPY joints keep separate typed name families because
    // their coordinate blocks have different shapes. A weld's position and
    // velocity ranges are empty, so a start-up state that listed one would be
    // stating a coordinate nobody owns.
    binding.revolute_joint_names.reserve(
        vehicle.revolute_joints.size());
    for (const VehicleRevoluteJointDefinition& joint :
         vehicle.revolute_joints) {
        binding.revolute_joint_names.push_back(qualified(joint.name));
    }

    binding.ball_rpy_joint_names.reserve(vehicle.ball_rpy_joints.size());
    for (const VehicleBallRpyJointDefinition& joint :
         vehicle.ball_rpy_joints) {
        binding.ball_rpy_joint_names.push_back(qualified(joint.name));
    }

    binding.translational_spring_damper_names.reserve(
        vehicle.translational_spring_dampers.size());
    for (const VehicleTranslationalSpringDamperDefinition& element :
         vehicle.translational_spring_dampers) {
        binding.translational_spring_damper_names.push_back(qualified(element.name));
    }

    binding.series_spring_viscous_damper_names.reserve(
        vehicle.series_spring_viscous_dampers.size());
    for (const VehicleSeriesSpringViscousDamperDefinition& element :
         vehicle.series_spring_viscous_dampers) {
        binding.series_spring_viscous_damper_names.push_back(qualified(element.name));
    }
    binding.point_to_point_series_spring_bilinear_damper_names.reserve(
        vehicle.point_to_point_series_spring_bilinear_dampers.size());
    for (const VehiclePointToPointSeriesSpringBilinearDamperDefinition& element :
         vehicle.point_to_point_series_spring_bilinear_dampers) {
        binding.point_to_point_series_spring_bilinear_damper_names.push_back(
            qualified(element.name));
    }
    return binding;
}

struct DeclaredMechanics {
    std::unique_ptr<multibody_model::MultibodyModel> model;
    std::unique_ptr<forces::VehicleForcePlan> forces;
    std::unique_ptr<forces::ActiveTorqueCouplePlan> torques;
    std::unique_ptr<forces::TyreRoadContactForcePlan> tyres;
    std::unique_ptr<multibody_constraints::MultibodyConstraints> constraints;
    std::vector<VehicleInstanceBinding> bindings;
    std::optional<VehicleContactTopology> contact;
};

// The constraints of all blocks and of the connections, or null where there are none. What they
// are not yet combined with is refused at the first of them.
std::unique_ptr<multibody_constraints::MultibodyConstraints> BuildConstraints(
    const MechanicalAssemblyInput& input, const multibody_model::MultibodyModel& model) {
    std::vector<multibody_constraints::Constraint> constraints;
    std::optional<internal::RecordLocation> first;
    const auto append = [&](const VehicleDefinition& mechanics) {
        VisitConstraintsInOrder(mechanics, [&]<class Record>(const Record& constraint) {
            if (!first) first.emplace(typeid(constraint), constraint.name, "name");
            const auto name = SolverObjectName(constraint.name);
            if constexpr (std::same_as<Record, VehicleCoordinateCouplingDefinition>) {
                multibody_constraints::CoordinateCouplingConstraint coupling{
                    name, {}, constraint.constant, constraint.may_be_redundant};
                for (const auto& term : constraint.terms) {
                    const auto joint = model.GetJointByName(SolverObjectName(term.joint_name));
                    coupling.terms.push_back({joint, term.coefficient});
                }
                constraints.push_back(std::move(coupling));
            } else {
                const auto frame = [&](const auto& address) {
                    return model.GetFrameByName(SolverObjectName(address));
                };
                const auto from = frame(constraint.first_frame_name);
                const auto to = frame(constraint.second_frame_name);
                if constexpr (std::same_as<Record, VehicleDistanceConstraintDefinition>)
                    constraints.push_back(multibody_constraints::DistanceConstraint{
                        name, from, to, constraint.distance_meters, constraint.may_be_redundant});
                else
                    constraints.push_back(multibody_constraints::FramePairConstraint{
                        name, from, to, constraint.origins_held_along,
                        constraint.held_rotation, constraint.may_be_redundant});
            }
        });
    };
    for (const auto& block : input.blocks) append(block.mechanics);
    append(input.connections);
    if (constraints.empty()) return nullptr;
    const auto refuse_with = [&](bool present, const char* what) {
        if (present)
            throw internal::RecordValidationError(
                first->record_type, first->record_name,
                std::string("constraints are not yet calculated together with ") + what,
                first->field_name);
    };
    for (const auto& block : input.blocks) {
        refuse_with(block.contact.has_value(), "wheel-rail contact");
        refuse_with(!block.mechanics.tyre_road_contacts.empty(), "tyres");
        refuse_with(!block.mechanics.angle_driven_frames.empty(), "frames driven by input angles");
    }
    return std::make_unique<multibody_constraints::MultibodyConstraints>(model,
                                                                         std::move(constraints));
}

DeclaredMechanics BuildDeclaration(const MechanicalAssemblyInput& input) {
    auto model = std::make_unique<multibody_model::MultibodyModel>();
    model->SetGravityVector(track_geometry::GravitationalAccelerationInInertial(
        input.gravitational_acceleration_meters_per_second_squared));
    const internal::SolverName solver_name = SolverObjectName;
    std::vector<VehicleInstanceBinding> bindings;
    std::optional<VehicleContactTopology> topology;
    std::vector<forces::ActiveTorqueCoupleDefinition> torque_couples;
    std::vector<forces::TyreRoadContactDefinition> tyres;
    for (const auto& block : input.blocks) {
        if (block.contact) {
            auto part = BuildVehicleContactTopology(block.mechanics, *block.contact);
            if (!topology)
                topology.emplace();
            std::ranges::move(part.carriers, std::back_inserter(topology->carriers));
            std::ranges::move(part.interfaces, std::back_inserter(topology->interfaces));
        }
        const std::string origin =
            block.instance_path.empty() ? "vehicle definition" : block.instance_path;
        internal::RequireVehicleMechanicalTrackStationLayoutInvariants(block.mechanics, origin);
        internal::AppendVehicleMultibodyModel(block.mechanics, solver_name, *model);
        for (const auto& torque : block.mechanics.active_torque_couples) {
            internal::RequireActiveTorqueBodyReferences(block.mechanics, torque, origin);
            torque_couples.push_back({solver_name(torque.channel_name),
                                      solver_name(torque.axis_provider_body_name),
                                      solver_name(torque.driven_body_name),
                                      solver_name(torque.reaction_body_name)});
        }
        for (auto tyre : block.mechanics.tyre_road_contacts) {
            internal::RequireTyreBodyReference(block.mechanics, tyre, origin);
            tyre.name = solver_name(std::move(tyre.name));
            tyre.wheel_body_name = solver_name(std::move(tyre.wheel_body_name));
            tyres.push_back(std::move(tyre));
        }
        if (!block.mechanics.rigid_bodies.empty()) {
            bindings.push_back(
                {solver_name(block.instance_path), CaptureBinding(block.mechanics, solver_name)});
        }
    }
    model->Finalize();
    forces::VehicleForceElementCollection elements;
    for (const auto& block : input.blocks)
        internal::AppendVehicleForceElements(block.mechanics, solver_name, *model, elements);
    internal::AppendVehicleForceElements(input.connections, solver_name, *model, elements);
    auto force_plan = std::make_unique<forces::VehicleForcePlan>(*model, std::move(elements));
    std::unique_ptr<forces::ActiveTorqueCouplePlan> torque_plan;
    if (!torque_couples.empty())
        torque_plan =
            std::make_unique<forces::ActiveTorqueCouplePlan>(*model, std::move(torque_couples));
    std::unique_ptr<forces::TyreRoadContactForcePlan> tyre_plan;
    if (!tyres.empty())
        tyre_plan = std::make_unique<forces::TyreRoadContactForcePlan>(*model, std::move(tyres));
    auto constraints = BuildConstraints(input, *model);
    return {std::move(model), std::move(force_plan), std::move(torque_plan), std::move(tyre_plan),
            std::move(constraints), std::move(bindings), std::move(topology)};
}

}  // namespace

std::string SolverObjectName(std::string address) {
    std::ranges::replace(address, '/', '.');
    return address;
}

AssembledVehicleSystem::AssembledVehicleSystem(
    std::unique_ptr<multibody_model::MultibodyModel> model,
    std::unique_ptr<forces::VehicleForcePlan> force_plan,
    std::unique_ptr<forces::WheelRailContactForcePlan> contact_force_plan,
    std::unique_ptr<forces::ActiveTorqueCouplePlan> active_torque_plan,
    std::unique_ptr<forces::TyreRoadContactForcePlan> tyre_road_contact_force_plan,
    std::unique_ptr<multibody_constraints::MultibodyConstraints> constraints,
    std::vector<VehicleInstanceBinding> instance_bindings,
    std::optional<VehicleContactTopology> checked_contact_topology)
    : model_(std::move(model)),
      force_plan_(std::move(force_plan)),
      contact_force_plan_(std::move(contact_force_plan)),
      active_torque_plan_(std::move(active_torque_plan)),
      tyre_road_contact_force_plan_(std::move(tyre_road_contact_force_plan)),
      constraints_(std::move(constraints)),
      instance_bindings_(std::move(instance_bindings)),
      checked_contact_topology_(std::move(checked_contact_topology)) {
    const system_assembly::SystemAssemblyDescription description(
        *model_, {.vehicle = force_plan_.get(),
                  .wheel_rail = contact_force_plan_.get(),
                  .active_torque = active_torque_plan_.get(),
                  .tyre_road = tyre_road_contact_force_plan_.get()},
        constraints_.get());
    system_ = std::make_unique<system_assembly::SystemInstance>(description);
    compiled_plan_ = std::make_unique<system_assembly::CompiledSystemPlan>(*system_);
}

AssembledVehicleSystem::~AssembledVehicleSystem() = default;

std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalDeclaration(
    const MechanicalAssemblyInput& input) {
    auto parts = BuildDeclaration(input);
    return std::unique_ptr<AssembledVehicleSystem>(new AssembledVehicleSystem(
        std::move(parts.model), std::move(parts.forces), nullptr, std::move(parts.torques),
        std::move(parts.tyres), std::move(parts.constraints), std::move(parts.bindings),
        std::move(parts.contact)));
}

std::unique_ptr<AssembledVehicleSystem> AssembleVehicleSystem(
    const VehicleDefinition& vehicle, double gravity,
    const VehicleContactDeclaration* wheel_rail_contact_declaration) {
    MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = gravity;
    auto& block = input.blocks.emplace_back();
    block.mechanics = vehicle;
    if (wheel_rail_contact_declaration)
        block.contact = *wheel_rail_contact_declaration;
    return AssembleMechanicalDeclaration(input);
}

std::unique_ptr<AssembledVehicleSystem> internal::VehicleInstanceAssembler::BuildMechanicalSystem(
    const MechanicalAssemblyInput& input, std::optional<track_geometry::TrackGeometry> line,
    const std::unordered_map<std::string, const FreeBodyStartupState*>& track_bodies) {
    auto parts = BuildDeclaration(input);
    std::unique_ptr<forces::WheelRailContactForcePlan> contact_plan;
    if (parts.contact) {
        for (auto& carrier : parts.contact->carriers) {
            const auto body = track_bodies.find(carrier.body_name);
            if (body == track_bodies.end())
                throw RecordValidationError(typeid(VehicleRigidBodyDefinition), carrier.body_name,
                                            "contact carrier body '" + carrier.body_name +
                                                "' requires track coordinates", "reference_frame");
            carrier.initial_projection_station_meters = body->second->track_station_meters;
            carrier.carrier_name = SolverObjectName(std::move(carrier.carrier_name));
            carrier.body_name = SolverObjectName(std::move(carrier.body_name));
        }
        for (auto& interface : parts.contact->interfaces) {
            interface.interface_name = SolverObjectName(std::move(interface.interface_name));
            interface.carrier_name = SolverObjectName(std::move(interface.carrier_name));
            interface.wheel_body_name = SolverObjectName(std::move(interface.wheel_body_name));
            if (auto& joint = interface.independent_wheel_revolute_joint)
                joint->joint_name = SolverObjectName(std::move(joint->joint_name));
        }
        if (!line)
            throw std::invalid_argument(
                "$.run.track is null: declared wheel-rail interfaces require a track");
        if (!input.contact)
            throw std::invalid_argument(
                "$.run.wheel_rail_contact is null: declared wheel-rail interfaces require contact settings");
        auto bound = AssembleWheelRailContact(*input.contact, input.track->cross_section);
        contact_plan = std::make_unique<forces::WheelRailContactForcePlan>(
            *parts.model, std::move(*line), std::move(bound->runtime_personality),
            input.track->irregularity, std::move(parts.contact->carriers),
            std::move(parts.contact->interfaces));
    }
    return std::unique_ptr<AssembledVehicleSystem>(new AssembledVehicleSystem(
        std::move(parts.model), std::move(parts.forces), std::move(contact_plan),
        std::move(parts.torques), std::move(parts.tyres), std::move(parts.constraints),
        std::move(parts.bindings)));
}

}  // namespace orvd::configuration
