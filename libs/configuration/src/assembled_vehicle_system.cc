#include "orvd/configuration/assembled_vehicle_system.h"

#include <algorithm>
#include <iterator>
#include <stdexcept>
#include <utility>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/system_assembly/system_assembly_description.h"
#include "orvd/track_geometry/track_inertial_frame.h"
#include "record_validation_error.h"
#include "track_initial_pose.h"
#include "vehicle_definition_invariants.h"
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
    std::vector<VehicleInstanceBinding> bindings;
    std::optional<VehicleContactTopology> contact;
};

DeclaredMechanics BuildDeclaration(const MechanicalAssemblyInput& input) {
    auto model = std::make_unique<multibody_model::MultibodyModel>();
    model->SetGravityVector(track_geometry::GravitationalAccelerationInInertial(
        input.gravitational_acceleration_meters_per_second_squared));
    const internal::SolverName solver_name = SolverObjectName;
    std::vector<VehicleInstanceBinding> bindings;
    std::optional<VehicleContactTopology> topology;
    for (const auto& block : input.blocks) {
        if (block.contact) {
            auto part = BuildVehicleContactTopology(block.mechanics, *block.contact);
            if (!topology)
                topology.emplace();
            std::ranges::move(part.carriers, std::back_inserter(topology->carriers));
            std::ranges::move(part.interfaces, std::back_inserter(topology->interfaces));
        }
        internal::RequireVehicleMechanicalTrackStationLayoutInvariants(
            block.mechanics, block.instance_path.empty() ? "vehicle definition" : block.instance_path);
        internal::AppendVehicleMultibodyModel(block.mechanics, solver_name, *model);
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
    return {std::move(model), std::move(force_plan), std::move(bindings), std::move(topology)};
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
    std::vector<forces::IndependentWheelActiveTorqueCoupleDefinition> active_torque_couples,
    std::vector<VehicleInstanceBinding> instance_bindings,
    std::optional<VehicleContactTopology> checked_contact_topology)
    : model_(std::move(model)),
      force_plan_(std::move(force_plan)),
      contact_force_plan_(std::move(contact_force_plan)),
      instance_bindings_(std::move(instance_bindings)),
      checked_contact_topology_(std::move(checked_contact_topology)) {
    const auto make_system = [&](const auto&... additional_plans) {
        const system_assembly::SystemAssemblyDescription description(*model_, *force_plan_,
                                                                     additional_plans...);
        return std::make_unique<system_assembly::SystemInstance>(description);
    };
    if (!active_torque_couples.empty()) {
        for (auto& torque : active_torque_couples) {
            torque.channel_name = SolverObjectName(std::move(torque.channel_name));
            torque.axis_provider_body_name =
                SolverObjectName(std::move(torque.axis_provider_body_name));
            torque.wheel_body_name = SolverObjectName(std::move(torque.wheel_body_name));
            torque.reaction_frame_body_name =
                SolverObjectName(std::move(torque.reaction_frame_body_name));
        }
        active_torque_plan_ = std::make_unique<forces::IndependentWheelActiveTorquePlan>(
            *model_, std::move(active_torque_couples));
        system_ = make_system(*contact_force_plan_, *active_torque_plan_);
    } else if (contact_force_plan_) {
        system_ = make_system(*contact_force_plan_);
    } else {
        system_ = make_system();
    }
    compiled_plan_ = std::make_unique<system_assembly::CompiledSystemPlan>(*system_);
}

AssembledVehicleSystem::~AssembledVehicleSystem() = default;

std::unique_ptr<AssembledVehicleSystem> AssembleMechanicalDeclaration(
    const MechanicalAssemblyInput& input) {
    auto parts = BuildDeclaration(input);
    return std::unique_ptr<AssembledVehicleSystem>(new AssembledVehicleSystem(
        std::move(parts.model), std::move(parts.forces), nullptr, {},
        std::move(parts.bindings), std::move(parts.contact)));
}

std::unique_ptr<AssembledVehicleSystem> AssembleVehicleSystem(
    const VehicleDefinition& vehicle, double gravity, const VehicleContactDeclaration* contact) {
    MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = gravity;
    auto& block = input.blocks.emplace_back();
    block.mechanics = vehicle;
    if (contact)
        block.contact = *contact;
    return AssembleMechanicalDeclaration(input);
}

std::unique_ptr<AssembledVehicleSystem> internal::VehicleInstanceAssembler::BuildMechanicalSystem(
    const MechanicalAssemblyInput& input, std::optional<track_geometry::TrackGeometry> line,
    const std::filesystem::path& data_root,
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
            RequireForwardContactCarrier(*body->second);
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
        if (!input.contact)
            throw std::invalid_argument(
                "$.run.contact: contact settings are required for the declared contact");
        const auto& settings = *input.contact;
        auto bound = AssembleWheelRailContact(
            data_root, settings.wheel, settings.computation, settings.rail_profile_identifier,
            settings.rail_profile_reference_vertical_offset_meters, input.track->cross_section);
        contact_plan = std::make_unique<forces::WheelRailContactForcePlan>(
            *parts.model, std::move(*line), std::move(bound->runtime_personality),
            input.track->irregularity, std::move(parts.contact->carriers),
            std::move(parts.contact->interfaces));
    }
    return std::unique_ptr<AssembledVehicleSystem>(new AssembledVehicleSystem(
        std::move(parts.model), std::move(parts.forces), std::move(contact_plan),
        input.active_torque_couples, std::move(parts.bindings)));
}

}  // namespace orvd::configuration
