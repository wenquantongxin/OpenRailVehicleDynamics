#include "orvd/equilibrium/solve_preload.h"

#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::equilibrium {
namespace {

using configuration::AssembledVehicleSystem;
using configuration::MechanicalAssemblyInput;
using configuration::SolverObjectName;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyModel;
using system_assembly::SystemRuntimeContext;
using wheel_rail_contact::WheelSide;

// Of the total weight, with moments taken over 1 m: an imbalance worth
// reporting, and a support that differs from zero by more than rounding.
constexpr double kBalanceTolerance = 1e-9;
constexpr double kSmallestSupport = 1e-12;

// A unit force acts on a coordinate with its direction cosine or its lever arm
// in metres. Effects this small are rounding.
constexpr double kNegligibleEffect = 1e-10;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("preload: " + detail);
}

double TotalWeight(const MechanicalAssemblyInput& input) {
    double mass = 0.0;
    for (const auto& block : input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies) mass += body.mass_kilograms;
    return mass * input.gravitational_acceleration_meters_per_second_squared;
}

// The stated positions, with every rate, internal force and nominal force zero.
std::unique_ptr<SystemRuntimeContext> MakeContextAtRest(
    const MechanicalAssemblyInput& input, const AssembledVehicleSystem& assembled,
    const configuration::InitialPositions& positions) {
    configuration::MechanicalInitialState state;
    for (const auto& pose : positions.free_bodies)
        state.free_bodies.push_back({pose, Vector3d::Zero(), Vector3d::Zero()});
    for (const auto& joint : positions.revolute_joints)
        state.revolute_joints.push_back({joint.joint_name, joint.position_radians, 0.0});
    for (const auto& joint : positions.ball_rpy_joints)
        state.ball_rpy_joints.push_back(
            {joint.joint_name, joint.roll_pitch_yaw_angles_radians, Vector3d::Zero()});
    for (const auto& joint : positions.prismatic_joints)
        state.prismatic_joints.push_back({joint.joint_name, joint.displacement_meters, 0.0});
    const auto append_internal_forces = [&](const configuration::VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.series_spring_viscous_dampers)
            state.series_spring_viscous_dampers.push_back({SolverObjectName(element.name), 0.0});
        for (const auto& element : mechanics.point_to_point_series_spring_bilinear_dampers)
            state.point_to_point_series_spring_bilinear_dampers.push_back(
                {SolverObjectName(element.name), 0.0});
    };
    for (const auto& block : input.blocks) append_internal_forces(block.mechanics);
    append_internal_forces(input.connections);
    return state.MakeInitialRuntimeContext(assembled);
}

struct NominalForce {
    const configuration::VehicleTranslationalSpringDamperDefinition* element;
    system_assembly::TranslationalSpringDamperIndex index;
    bool kept;
    Vector3d on_reference_end_in_reference_frame;
};

std::vector<NominalForce> CollectNominalForces(const MechanicalAssemblyInput& input,
                                               const system_assembly::SystemInstance& system,
                                               std::span<const std::string> kept_elements) {
    std::vector<NominalForce> forces;
    const auto append = [&](const configuration::VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.translational_spring_dampers) {
            const auto name = SolverObjectName(element.name);
            forces.push_back({&element, system.GetTranslationalSpringDamperIndexByName(name), false,
                              Vector3d::Zero()});
        }
    };
    for (const auto& block : input.blocks) append(block.mechanics);
    append(input.connections);

    for (const std::string& name : kept_elements) {
        const auto force = std::ranges::find(
            forces, name, [](const NominalForce& candidate) { return candidate.element->name; });
        if (force == forces.end())
            Reject("kept element '" + name + "' is not a translational spring-damper");
        const configuration::TranslationalSpringDamperNominalForce* stated = nullptr;
        for (const auto& block : input.blocks)
            for (const auto& record : block.translational_spring_dampers)
                if (record.element_name == name) stated = &record;
        if (!stated) Reject("kept element '" + name + "' has no stated nominal force");
        force->kept = true;
        force->on_reference_end_in_reference_frame =
            stated->force_on_reference_end_in_reference_frame_newtons;
    }
    return forces;
}

// A wheel-rail interface and the generalized force of a unit support on it.
struct WheelSupport {
    std::string interface_name;
    std::string carrier_body_name;
    WheelSide side;
    VectorXd unit_generalized_force;
};

std::vector<WheelSupport> CollectWheelSupports(
    const MechanicalAssemblyInput& input, const AssembledVehicleSystem& assembled,
    const multibody_model::MultibodyEvaluationContext& context,
    const track_geometry::TrackGeometry* line,
    const std::vector<configuration::ResolvedBodyPlacement>& placements) {
    std::vector<WheelSupport> supports;
    const auto* topology = assembled.checked_contact_topology();
    if (!topology) return supports;
    if (!input.contact) Reject("declared wheel-rail interfaces require contact settings");
    const auto& model = assembled.model();
    for (const auto& interface : topology->interfaces) {
        const auto& carrier =
            *std::ranges::find(topology->carriers, interface.carrier_name,
                               &forces::WheelRailContactCarrierDefinition::carrier_name);
        const auto placement = std::ranges::find(placements, SolverObjectName(carrier.body_name),
                                                 &configuration::ResolvedBodyPlacement::body_name);
        if (placement == placements.end())
            Reject("contact carrier body '" + carrier.body_name + "' requires track coordinates");
        const Vector3d down = line->EvaluateTrackFrame(placement->track_station_meters)
                                  .pose()
                                  .rotation_inertial_from_track()
                                  .col(2);

        // The wheel turns about the axle, so a point on it has the same
        // coordinates in the wheel's frame as in the carrier's.
        const double datum = input.contact->wheel.wheel_lateral_datum_magnitude_meters;
        const Vector3d profile_origin_in_wheel =
            (interface.side == WheelSide::kRight ? datum : -datum) *
            carrier.rotation_body_from_nonspinning_wheel_profile.col(1);
        const std::array unit_support{multibody_model::AppliedBodyWrench{
            model.GetRigidBodyByName(SolverObjectName(interface.wheel_body_name)),
            profile_origin_in_wheel, model.world_frame(), Vector3d::Zero(), -down}};
        VectorXd generalized_force(model.num_generalized_velocities());
        model.CalcBodyWrenchAppliedGeneralizedForces(context, unit_support, generalized_force);
        supports.push_back({interface.interface_name, carrier.body_name, interface.side,
                            std::move(generalized_force)});
    }
    return supports;
}

// The address of the body or joint the coordinates belong to. One of each may
// share a solver name.
std::string OwnerAddress(const MechanicalAssemblyInput& input, const MultibodyModel& model,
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

std::vector<GeneralizedForceImbalance> ListImbalances(const MechanicalAssemblyInput& input,
                                                      const MultibodyModel& model,
                                                      const VectorXd& residual, double tolerance) {
    std::vector<GeneralizedForceImbalance> imbalances;
    for (const auto& block : model.coordinate_blocks())
        for (int component = 0; component < block.velocities.size(); ++component) {
            const double missing = residual[block.velocities.start() + component];
            if (std::abs(missing) > tolerance)
                imbalances.push_back(
                    {OwnerAddress(input, model, block), block.kind, component, missing});
        }
    return imbalances;
}

}  // namespace

PreloadSolution SolvePreload(const MechanicalAssemblyInput& input,
                             std::span<const std::string> kept_elements) {
    // The declaration carries the contact topology but no contact force.
    const auto assembled = configuration::AssembleMechanicalDeclaration(input);
    if (assembled->tyre_road_contact_force_plan())
        Reject("a tyre has no force law at rest; a road vehicle is balanced at a stated speed");
    const auto& model = assembled->model();
    const auto& system = assembled->system();

    std::optional<track_geometry::TrackGeometry> line;
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    std::vector<configuration::ResolvedBodyPlacement> placements;
    const auto initial =
        configuration::PlaceMechanicalInitialState(input, line ? &*line : nullptr, placements);
    const auto context = MakeContextAtRest(input, *assembled, initial.PositionsInWorld());

    auto nominal_forces = CollectNominalForces(input, system, kept_elements);
    for (const NominalForce& force : nominal_forces)
        if (force.kept)
            system.SetNominalForce(*context, force.index,
                                   force.on_reference_end_in_reference_frame);
    const auto component =
        system.GetMultibodyComponentView(*context, system.multibody_component());
    const auto supports = CollectWheelSupports(input, *assembled, component.context(),
                                               line ? &*line : nullptr, placements);

    const VectorXd at_rest = VectorXd::Zero(model.num_generalized_velocities());
    const auto balance = [&] {
        return assembled->compiled_plan().CalcGeneralizedForceBalance(*context, at_rest);
    };
    const auto start = balance();
    const double weight = TotalWeight(input);

    std::vector<std::pair<NominalForce*, int>> unknown_components;
    for (NominalForce& force : nominal_forces)
        for (int axis = 0; axis < 3; ++axis)
            if (!force.kept && force.element->stiffness_newtons_per_meter[axis] != 0.0)
                unknown_components.emplace_back(&force, axis);
    const auto component_count = static_cast<Eigen::Index>(unknown_components.size());
    const auto unknown_count = component_count + static_cast<Eigen::Index>(supports.size());

    // What a unit of each unknown applies. The force law is affine in the
    // nominal force, so an increment of any size gives it without truncation.
    Eigen::MatrixXd applied(at_rest.size(), unknown_count);
    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto [force, axis] = unknown_components[static_cast<std::size_t>(column)];
        system.SetNominalForce(*context, force->index, weight * Vector3d::Unit(axis));
        applied.col(column) = (balance().vehicle - start.vehicle) / weight;
        system.SetNominalForce(*context, force->index, Vector3d::Zero());
    }
    for (std::size_t i = 0; i < supports.size(); ++i)
        applied.col(component_count + static_cast<Eigen::Index>(i)) =
            supports[i].unit_generalized_force;

    PreloadSolution solution;
    solution.unknown_count = static_cast<int>(unknown_count);
    VectorXd unknowns = VectorXd::Zero(unknown_count);
    const double largest_effect =
        applied.size() == 0 ? 0.0 : applied.colwise().norm().maxCoeff();
    if (largest_effect > kNegligibleEffect) {
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> decomposition;
        // The threshold is taken relative to the largest pivot.
        decomposition.setThreshold(kNegligibleEffect * std::max(1.0, 1.0 / largest_effect));
        decomposition.compute(applied);
        solution.rank = static_cast<int>(decomposition.rank());
        unknowns = decomposition.solve(start.Residual());
    }

    for (Eigen::Index column = 0; column < component_count; ++column) {
        const auto [force, axis] = unknown_components[static_cast<std::size_t>(column)];
        force->on_reference_end_in_reference_frame[axis] = unknowns[column];
    }
    for (const NominalForce& force : nominal_forces) {
        system.SetNominalForce(*context, force.index, force.on_reference_end_in_reference_frame);
        solution.nominal_forces.push_back(
            {force.element->name, force.on_reference_end_in_reference_frame});
    }

    // The imbalance of the solution as it is recorded.
    VectorXd residual = balance().Residual();
    if (const auto* topology = assembled->checked_contact_topology())
        for (const auto& carrier : topology->carriers)
            solution.support_forces.push_back({carrier.body_name});
    for (std::size_t i = 0; i < supports.size(); ++i) {
        const WheelSupport& support = supports[i];
        const double force = unknowns[component_count + static_cast<Eigen::Index>(i)];
        if (!(force > kSmallestSupport * weight))
            throw std::runtime_error(
                std::format("preload: the solution gives interface '{}' a support of {} N, not a "
                            "compressive one",
                            support.interface_name, force));
        residual -= force * support.unit_generalized_force;
        auto& pair = *std::ranges::find(
            solution.support_forces, support.carrier_body_name,
            &configuration::WheelPairTargetSupportForces::station_reference_body_name);
        (support.side == WheelSide::kLeft ? pair.left_support_force_newtons
                                          : pair.right_support_force_newtons) = force;
    }
    solution.imbalances = ListImbalances(input, model, residual, kBalanceTolerance * weight);
    return solution;
}

}  // namespace orvd::equilibrium
