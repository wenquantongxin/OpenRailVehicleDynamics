#include "vehicle_at_rest.h"

#include <format>
#include <stdexcept>
#include <string_view>
#include <variant>

namespace orvd::equilibrium {

using configuration::MechanicalAssemblyInput;
using configuration::SolverObjectName;

double internal::TotalWeight(const MechanicalAssemblyInput& input) {
    double mass = 0.0;
    for (const auto& block : input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies) mass += body.mass_kilograms;
    return mass * input.gravitational_acceleration_meters_per_second_squared;
}

void internal::RequireNoTyres(const configuration::AssembledVehicleSystem& assembled) {
    if (assembled.tyre_road_contact_force_plan())
        throw std::invalid_argument(
            "a tyre has no force law at rest; a road vehicle is balanced at a stated speed");
}

MechanicalAssemblyInput internal::RelaxSeriesElements(MechanicalAssemblyInput input) {
    for (auto& block : input.blocks) {
        block.series_spring_viscous_dampers.clear();
        block.point_to_point_series_spring_bilinear_dampers.clear();
    }
    const auto relax = [](const configuration::VehicleDefinition& mechanics,
                          configuration::MechanicalAssemblyBlock& block) {
        for (const auto& element : mechanics.series_spring_viscous_dampers)
            block.series_spring_viscous_dampers.push_back({element.name, 0.0});
        for (const auto& element : mechanics.point_to_point_series_spring_bilinear_dampers)
            block.point_to_point_series_spring_bilinear_dampers.push_back({element.name, 0.0});
    };
    for (auto& block : input.blocks) relax(block.mechanics, block);
    // Records carry full addresses. Any block can hold those of the connections.
    if (!input.blocks.empty()) relax(input.connections, input.blocks.front());
    return input;
}

std::unique_ptr<system_assembly::SystemRuntimeContext> internal::MakeContextWithoutRates(
    const MechanicalAssemblyInput& input, const configuration::AssembledVehicleSystem& assembled,
    const track_geometry::TrackGeometry* line,
    std::vector<configuration::ResolvedBodyPlacement>& placements) {
    auto state = configuration::PlaceMechanicalInitialState(input, line, placements);
    for (auto& body : state.free_bodies) {
        body.origin_velocity_in_world_meters_per_second.setZero();
        body.angular_velocity_in_body_radians_per_second.setZero();
    }
    for (auto& joint : state.revolute_joints) joint.angular_rate_radians_per_second = 0.0;
    for (auto& joint : state.ball_rpy_joints)
        joint.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second
            .setZero();
    for (auto& joint : state.prismatic_joints) joint.linear_rate_meters_per_second = 0.0;
    return state.MakeInitialRuntimeContext(assembled);
}

internal::VehicleOnTrack::VehicleOnTrack(const MechanicalAssemblyInput& stated)
    : input(RelaxSeriesElements(stated)), total_weight(TotalWeight(stated)) {
    configuration::RequireNominalForces(stated);
    for (auto& block : input.blocks) block.wheel_pair_target_support_forces.clear();
    if (input.contact) input.contact->rail_profile_reference_vertical_offset_meters = 0.0;
    auto on_smooth_track = input;
    if (on_smooth_track.track) on_smooth_track.track->irregularity = nullptr;
    assembled = configuration::AssembleMechanicalModel(on_smooth_track);
    RequireNoTyres(*assembled);
    if (input.track) line.emplace(configuration::BuildTrackGeometry(input.track->geometry));
    std::vector<configuration::ResolvedBodyPlacement> placements;
    context = MakeContextWithoutRates(input, *assembled, line ? &*line : nullptr, placements);
}

void internal::RequireSupport(const std::string& interface_name, double force,
                              double total_weight) {
    if (!(force > 1e-12 * total_weight))
        throw std::runtime_error(std::format(
            "the solution gives interface '{}' a support of {} N, not a compressive one",
            interface_name, force));
}

std::string internal::OwnerAddress(const MechanicalAssemblyInput& input,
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

}  // namespace orvd::equilibrium
