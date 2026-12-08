#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <numbers>
#include <stdexcept>
#include <string>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace {

using Eigen::Vector3d;
namespace cfg = orvd::configuration;

void RequireVector(const Vector3d& actual, const Vector3d& expected, const char* quantity) {
    for (int i = 0; i < 3; ++i) {
        const double magnitude = std::abs(expected[i]);
        const double tolerance = magnitude < 1e-8 ? 1e-8 : 1e-8 * magnitude;
        if (!(std::abs(actual[i] - expected[i]) <= tolerance))
            throw std::runtime_error(quantity);
    }
}

void CheckSharedAngle(bool horizontal_slide) {
    constexpr double displacement = 0.4;
    constexpr double slide_rate = 0.5;
    constexpr double spin_rate = 2.0;
    const Vector3d slide_axis = horizontal_slide ? Vector3d::UnitX() : Vector3d::UnitZ();
    cfg::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = 9.81;
    auto& block = input.blocks.emplace_back();
    auto& mechanics = block.mechanics;
    mechanics.vehicle_name = "pair";
    mechanics.mechanical_definition_identifier = "pair_mechanics";
    const auto add_body = [&](const std::string& name, bool free = false) {
        mechanics.rigid_bodies.push_back({.name = name, .moves_freely_in_world = free,
            .mass_kilograms = 1.0,
            .inertia_moments_about_center_of_mass_kilogram_square_meters = Vector3d::Ones()});
    };
    add_body("base", true);
    block.free_bodies.emplace_back(cfg::WorldBodyInitialState{
        {"base"}, Vector3d::Zero(), Vector3d::Zero()});
    const std::array<std::string, 2> sides{"left", "right"};
    for (const auto& side : sides) {
        add_body(side + "_carrier");
        add_body(side + "_wheel");
        mechanics.angle_driven_frames.push_back({
            .name = side + "_mount", .parent_frame_name = "base",
            .zero_position_in_parent_frame_meters = {0.0, side == "left" ? 1.0 : -1.0, 0.0},
            .axis_in_parent_frame = Vector3d::UnitZ(), .angle_channel_name = "azimuth"});
        mechanics.prismatic_joints.push_back(
            {side + "_slide", side + "_mount", side + "_carrier", slide_axis, 0.0});
        mechanics.revolute_joints.push_back(
            {side + "_spin", side + "_carrier", side + "_wheel", Vector3d::UnitY(), 0.0});
        block.prismatic_joints.push_back({side + "_slide", displacement, slide_rate});
        block.revolute_joints.push_back({side + "_spin", 0.2, spin_rate});
    }

    const auto scenario = cfg::AssembleMechanicalSystem(input);
    const auto& model = scenario.vehicle_system->model();
    const auto& system = scenario.vehicle_system->system();
    auto& context = *scenario.initial_context;
    const auto names = model.angle_parameter_names();
    if (model.num_generalized_positions() != 11 || model.num_generalized_velocities() != 10 ||
        names.size() != 1 || names.front() != "azimuth" || context.held_inputs().angles_radians.size() != 1)
        throw std::runtime_error("two corners on a free base must have 11 q, 10 v and one shared angle");

    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
    for (const double angle : {0.0, 0.6, std::numbers::pi / 2}) {
        system.SetHeldInputs(context, {.angles_radians = std::array{angle}});
        const Vector3d spin_axis{-std::sin(angle), std::cos(angle), 0.0};
        const Vector3d slide_direction = horizontal_slide
            ? Vector3d{std::cos(angle), std::sin(angle), 0.0} : Vector3d::UnitZ();
        for (const auto& side : sides) {
            const auto wheel = model.GetRigidBodyByName(side + "_wheel");
            const auto pose = model.CalcPoseInWorld(component.context(), wheel);
            const auto velocity = model.CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                component.context(), wheel);
            const Vector3d origin{0.0, side == "left" ? 1.0 : -1.0, 0.0};
            RequireVector(pose.translation(), origin + displacement * slide_direction,
                          "wheel center does not follow the declared slide axis");
            RequireVector(velocity.translational_velocity_at_frame_origin_meters_per_second(),
                          slide_rate * slide_direction, "wrong slide velocity");
            RequireVector(velocity.angular_velocity_radians_per_second(), spin_rate * spin_axis,
                          "wheel angular velocity does not follow the shared angle");
        }
    }
}

}  // namespace

int main() {
    try {
        CheckSharedAngle(false);
        CheckSharedAngle(true);
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
