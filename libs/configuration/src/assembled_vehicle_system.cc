#include "orvd/configuration/assembled_vehicle_system.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "orvd/configuration/assemble_vehicle_multibody_model.h"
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

}  // namespace

std::string SolverObjectName(std::string address) {
    std::ranges::replace(address, '/', '.');
    return address;
}

void internal::AppendContactTopology(
    const VehicleContactTopology& source, const SolverName& solver_name,
    const std::function<double(const std::string&)>& initial_station,
    VehicleContactTopology& dest) {
    for (auto carrier : source.carriers) {
        carrier.initial_projection_station_meters = initial_station(carrier.body_name);
        carrier.carrier_name = solver_name(carrier.carrier_name);
        carrier.body_name = solver_name(carrier.body_name);
        dest.carriers.push_back(std::move(carrier));
    }
    for (auto interface : source.interfaces) {
        interface.interface_name = solver_name(interface.interface_name);
        interface.carrier_name = solver_name(interface.carrier_name);
        interface.wheel_body_name = solver_name(interface.wheel_body_name);
        if (auto& joint = interface.independent_wheel_revolute_joint)
            joint->joint_name = solver_name(joint->joint_name);
        dest.interfaces.push_back(std::move(interface));
    }
    for (auto torque : source.active_torque_couples) {
        torque.channel_name = solver_name(torque.channel_name);
        torque.axis_provider_body_name = solver_name(torque.axis_provider_body_name);
        torque.wheel_body_name = solver_name(torque.wheel_body_name);
        torque.reaction_frame_body_name = solver_name(torque.reaction_frame_body_name);
        dest.active_torque_couples.push_back(std::move(torque));
    }
}

std::vector<VehicleInstanceBinding> internal::CaptureVehicleInstanceBindings(
    const VehicleDefinition& vehicle, const ConsistDefinition& consist) {
    internal::RequireVehicleMechanicalTrackStationLayoutInvariants(vehicle, "vehicle definition");
    if (consist.vehicles.empty()) {
        throw std::invalid_argument("consist has no vehicle instances");
    }
    std::vector<VehicleInstanceBinding> bindings;
    std::unordered_set<std::string> names;
    for (const auto& entry : consist.vehicles) {
        if ((!entry.instance_name.empty() || consist.vehicles.size() == 1) &&
            names.insert(entry.instance_name).second &&
            std::isfinite(entry.station_offset_meters) &&
            entry.vehicle_name == vehicle.vehicle_name &&
            entry.mechanical_definition_identifier == vehicle.mechanical_definition_identifier) {
            bindings.push_back(
                {entry.instance_name,
                 CaptureBinding(vehicle, VehicleInstanceNames(entry.instance_name))});
        } else {
            throw std::invalid_argument(
                "consist vehicle instance has an invalid name, placement or vehicle identity");
        }
    }
    return bindings;
}

AssembledVehicleSystem::AssembledVehicleSystem(
    std::unique_ptr<multibody_model::MultibodyModel> model,
    std::unique_ptr<forces::VehicleForcePlan> force_plan,
    std::unique_ptr<forces::WheelRailContactForcePlan> contact_force_plan,
    std::unique_ptr<forces::IndependentWheelActiveTorquePlan> active_torque_plan,
    std::vector<VehicleInstanceBinding> instance_bindings,
    std::optional<VehicleContactTopology> checked_contact_topology)
    : model_(std::move(model)),
      force_plan_(std::move(force_plan)),
      contact_force_plan_(std::move(contact_force_plan)),
      active_torque_plan_(std::move(active_torque_plan)),
      instance_bindings_(std::move(instance_bindings)),
      checked_contact_topology_(std::move(checked_contact_topology)) {
    const auto make_system = [&](const auto&... additional_plans) {
        const system_assembly::SystemAssemblyDescription description(*model_, *force_plan_,
                                                                     additional_plans...);
        return std::make_unique<system_assembly::SystemInstance>(description);
    };
    if (active_torque_plan_)
        system_ = make_system(*contact_force_plan_, *active_torque_plan_);
    else if (contact_force_plan_)
        system_ = make_system(*contact_force_plan_);
    else
        system_ = make_system();
    compiled_plan_ = std::make_unique<system_assembly::CompiledSystemPlan>(*system_);
}

AssembledVehicleSystem::~AssembledVehicleSystem() = default;

std::unique_ptr<AssembledVehicleSystem> AssembleVehicleSystem(
    const VehicleDefinition& vehicle,
    double gravitational_acceleration_magnitude_meters_per_second_squared,
    const VehicleContactDeclaration* contact_declaration) {
    std::optional<VehicleContactTopology> checked_contact_topology;
    if (contact_declaration != nullptr) {
        checked_contact_topology = BuildVehicleContactTopology(vehicle, *contact_declaration);
    }
    internal::RequireVehicleMechanicalTrackStationLayoutInvariants(
        vehicle, "vehicle definition");
    std::vector<VehicleInstanceBinding> bindings{
        {"", CaptureBinding(vehicle, internal::VehicleInstanceNames(""))}};

    std::unique_ptr<multibody_model::MultibodyModel> model =
        AssembleVehicleMultibodyModel(
            vehicle,
            gravitational_acceleration_magnitude_meters_per_second_squared);
    std::unique_ptr<forces::VehicleForcePlan> force_plan =
        BuildVehicleForcePlan(vehicle, *model);

    return std::unique_ptr<AssembledVehicleSystem>(
        new AssembledVehicleSystem(std::move(model), std::move(force_plan), nullptr, nullptr,
                                   std::move(bindings), std::move(checked_contact_topology)));
}

std::unique_ptr<AssembledVehicleSystem> AssembledVehicleSystem::AssembleWithWheelRailContact(
    const VehicleDefinition& vehicle, std::vector<VehicleInstanceBinding> instance_bindings,
    std::span<const PointToPointLinearSpringDamperDefinition> linear_springs,
    std::span<const PointToPointHystereticSpringDefinition> hysteretic_springs,
    double gravitational_acceleration_magnitude_meters_per_second_squared,
    track_geometry::TrackGeometry line,
    std::unique_ptr<wheel_rail_contact::WheelRailContactRuntimePersonality> personality,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> track_irregularity,
    std::vector<forces::WheelRailContactCarrierDefinition> carriers,
    std::vector<forces::WheelRailContactInterfaceDefinition> interfaces,
    std::vector<forces::IndependentWheelActiveTorqueCoupleDefinition> active_torque_couples) {
    internal::RequireVehicleMechanicalTrackStationLayoutInvariants(
        vehicle, "vehicle definition");
    auto model = std::make_unique<multibody_model::MultibodyModel>();
    model->SetGravityVector(track_geometry::GravitationalAccelerationInInertial(
        gravitational_acceleration_magnitude_meters_per_second_squared));
    for (const auto& entry : instance_bindings) {
        internal::AppendVehicleMultibodyModel(
            vehicle, internal::VehicleInstanceNames(entry.instance_name), *model);
    }
    model->Finalize();
    forces::VehicleForceElementCollection elements;
    for (const auto& entry : instance_bindings) {
        internal::AppendVehicleForceElements(
            vehicle, internal::VehicleInstanceNames(entry.instance_name), *model, elements);
    }
    internal::AppendPointToPointLinearSpringDampers(
        linear_springs, internal::VehicleInstanceNames(""), *model, elements);
    internal::AppendPointToPointHystereticSprings(
        hysteretic_springs, internal::VehicleInstanceNames(""), *model, elements);
    auto force_plan = std::make_unique<forces::VehicleForcePlan>(*model, std::move(elements));
    auto contact_force_plan =
        std::make_unique<forces::WheelRailContactForcePlan>(
            *model, std::move(line), std::move(personality),
            std::move(track_irregularity),
            std::move(carriers), std::move(interfaces));
    std::unique_ptr<forces::IndependentWheelActiveTorquePlan>
        active_torque_plan;
    if (!active_torque_couples.empty()) {
        active_torque_plan =
            std::make_unique<forces::IndependentWheelActiveTorquePlan>(
                *model, std::move(active_torque_couples));
    }
    return std::unique_ptr<AssembledVehicleSystem>(new AssembledVehicleSystem(
        std::move(model), std::move(force_plan), std::move(contact_force_plan),
        std::move(active_torque_plan), std::move(instance_bindings)));
}

std::unique_ptr<AssembledVehicleSystem> internal::VehicleInstanceAssembler::BuildMechanicalSystem(
    const MechanicalAssemblyInput& input, std::optional<track_geometry::TrackGeometry> line,
    const std::filesystem::path& data_root,
    const std::unordered_map<std::string, const FreeBodyStartupState*>& track_bodies) {
    auto model = std::make_unique<multibody_model::MultibodyModel>();
    model->SetGravityVector(track_geometry::GravitationalAccelerationInInertial(
        input.gravitational_acceleration_meters_per_second_squared));
    const SolverName solver_name = SolverObjectName;
    std::vector<VehicleInstanceBinding> bindings;
    VehicleContactTopology topology;
    for (const auto& block : input.blocks) {
        if (!block.contact)
            RequireVehicleMechanicalTrackStationLayoutInvariants(block.mechanics, block.instance_path);
        AppendVehicleMultibodyModel(block.mechanics, solver_name, *model);
        if (!block.mechanics.rigid_bodies.empty()) {
            bindings.push_back(
                {solver_name(block.instance_path), CaptureBinding(block.mechanics, solver_name)});
        }
        if (block.contact) {
            const auto local = BuildVehicleContactTopology(block.mechanics, *block.contact);
            AppendContactTopology(
                local, solver_name,
                [&](const std::string& body) {
                    const auto found = track_bodies.find(body);
                    if (found == track_bodies.end()) {
                        throw RecordValidationError(
                            typeid(VehicleRigidBodyDefinition), body,
                            "contact carrier body '" + body + "' requires track coordinates");
                    }
                    RequireForwardContactCarrier(*found->second);
                    return found->second->track_station_meters;
                },
                topology);
        }
    }
    model->Finalize();
    forces::VehicleForceElementCollection elements;
    for (const auto& block : input.blocks)
        AppendVehicleForceElements(block.mechanics, solver_name, *model, elements);
    AppendVehicleForceElements(input.connections, solver_name, *model, elements);
    auto force_plan = std::make_unique<forces::VehicleForcePlan>(*model, std::move(elements));
    std::unique_ptr<forces::WheelRailContactForcePlan> contact_plan;
    if (!topology.carriers.empty()) {
        if (!input.contact)
            throw std::invalid_argument(
                "$.run.contact: contact settings are required for the declared contact");
        const auto& settings = *input.contact;
        auto bound = AssembleWheelRailContact(
            data_root, settings.wheel, settings.computation, settings.rail_profile_identifier,
            settings.rail_profile_reference_vertical_offset_meters, input.track->cross_section);
        contact_plan = std::make_unique<forces::WheelRailContactForcePlan>(
            *model, std::move(*line), std::move(bound->runtime_personality),
            input.track->irregularity, std::move(topology.carriers),
            std::move(topology.interfaces));
    }
    return std::unique_ptr<AssembledVehicleSystem>(
        new AssembledVehicleSystem(std::move(model), std::move(force_plan), std::move(contact_plan),
                                   nullptr, std::move(bindings)));
}

}  // namespace orvd::configuration
