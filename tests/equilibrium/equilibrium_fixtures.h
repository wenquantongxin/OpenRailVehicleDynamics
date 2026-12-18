#pragma once

// Small mechanical systems, library vehicles and checks for the tests of the
// equilibrium solvers.

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "configuration/standard_gauge_fixture.h"
#include "installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_definition.h"

namespace orvd::test {

namespace cfg = orvd::configuration;
using Eigen::Vector3d;

inline constexpr double kGravity = 9.81;
inline int failure_count = 0;

inline void Expect(bool condition, const std::string& description) {
    if (!condition) {
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    }
}

inline void ExpectNear(double actual, double expected, double tolerance,
                       const std::string& description) {
    if (!(std::abs(actual - expected) <= tolerance)) {
        std::printf("FAIL %s: %.12g, expected %.12g\n", description.c_str(), actual, expected);
        ++failure_count;
    }
}

// The refusal's message, or nothing when the call succeeds.
template <class Refusal>
std::string RefusalOf(const std::function<void()>& call) {
    try {
        call();
    } catch (const Refusal& error) {
        return error.what();
    }
    return {};
}

inline cfg::VehicleRigidBodyDefinition Body(const std::string& name, double mass,
                                            const Vector3d& centre, bool free = true) {
    return {.name = name,
            .moves_freely_in_world = free,
            .mass_kilograms = mass,
            .center_of_mass_in_body_frame_meters = centre,
            .inertia_moments_about_center_of_mass_kilogram_square_meters =
                Vector3d::Constant(mass)};
}

inline cfg::WorldBodyInitialState AtWorld(const std::string& name, const Vector3d& position) {
    return {{name, position, Eigen::Quaterniond::Identity()}, Vector3d::Zero(), Vector3d::Zero()};
}

inline cfg::VehicleTranslationalSpringDamperDefinition VerticalSpring(const std::string& name,
                                                                      const std::string& on_body,
                                                                      const std::string& support) {
    return {.name = name,
            .reference_frame_name = on_body,
            .opposite_frame_name = support,
            .stiffness_newtons_per_meter = {0.0, 0.0, 1e6}};
}

inline cfg::MechanicalAssemblyInput EmptyInput() {
    cfg::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = kGravity;
    return input;
}

inline cfg::MechanicalAssemblyBlock& AddInstance(cfg::MechanicalAssemblyInput& input,
                                                 const std::string& path = {}) {
    auto& block = input.blocks.emplace_back();
    block.instance_path = path;
    block.mechanics.vehicle_name = "equilibrium fixture";
    block.mechanics.mechanical_definition_identifier = "equilibrium_fixture";
    return block;
}

// A free block at the world origin on vertical springs without preload. Each spring reaches
// from the block to the world point it coincides with in that pose.
inline cfg::MechanicalAssemblyInput BlockOnSprings(double mass, const Vector3d& centre,
                                                   const std::vector<Vector3d>& points) {
    auto input = EmptyInput();
    auto& block = AddInstance(input);
    block.mechanics.rigid_bodies.push_back(Body("block", mass, centre));
    block.free_bodies.push_back(AtWorld("block", Vector3d::Zero()));
    for (std::size_t i = 0; i < points.size(); ++i) {
        const std::string number = std::to_string(i);
        block.mechanics.fixed_frames.push_back({"leg" + number, "block", points[i]});
        block.mechanics.fixed_frames.push_back({"foot" + number, "world", points[i]});
        block.mechanics.translational_spring_dampers.push_back(
            VerticalSpring("spring" + number, "leg" + number, "foot" + number));
        block.translational_spring_dampers.push_back({"spring" + number, Vector3d::Zero()});
    }
    return input;
}

inline cfg::MechanicalAssemblyTrack StraightTrack(const std::filesystem::path& root) {
    return {cfg::LoadTrackGeometryRecordFromJsonFile(
                root / "track_library/geometries/straight_level_2000m.json"),
            LoadStandardGaugeCrossSection(root), nullptr};
}

// A library vehicle in its start-up state at 60 km/h on straight, level track.
inline cfg::MechanicalAssemblyInput LibraryVehicle(const std::filesystem::path& root,
                                                   const char* vehicle) {
    const auto directory = root / "vehicle_library" / vehicle;
    return ContactAssemblyInput(
        cfg::LoadVehicleDefinitionFromJsonFile(directory / "vehicle_definition.json"),
        cfg::LoadResolvedStartupStateFromJsonFile(directory /
                                                  "startup_states/moving_startup_60kmh.json"),
        ReferenceContact(root, vehicle), StraightTrack(root));
}

// The same vehicle drawn at rest: its pose and nominal forces, without wheel
// loads, series forces, speeds or a rail offset.
inline cfg::MechanicalAssemblyInput StandingDraft(const std::filesystem::path& root,
                                                  const char* vehicle) {
    auto input = LibraryVehicle(root, vehicle);
    auto& block = input.blocks.front();
    block.wheel_pair_target_support_forces.clear();
    block.series_spring_viscous_dampers.clear();
    block.point_to_point_series_spring_bilinear_dampers.clear();
    for (auto& body : block.free_bodies) {
        auto& state = std::get<cfg::FreeBodyStartupState>(body);
        state.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second
            .setZero();
        state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second
            .setZero();
    }
    for (auto& joint : block.revolute_joints) joint.angular_rate_radians_per_second = 0.0;
    input.contact->rail_profile_reference_vertical_offset_meters =
        std::numeric_limits<double>::quiet_NaN();
    return input;
}

// A wheelset of GZ18's wheels whose mass centre lies to the right. Its left
// interface is declared first, and it has turned about its axle.
inline cfg::MechanicalAssemblyInput Wheelset(const std::filesystem::path& root, double mass,
                                             double centre_to_the_right, double axle_height) {
    using wheel_rail_contact::WheelSide;
    auto input = EmptyInput();
    input.track = StraightTrack(root);
    auto& block = AddInstance(input);
    block.uses_track_coordinates = true;
    block.mechanics.rigid_bodies.push_back(Body("axle", mass, {0.0, centre_to_the_right, 0.0}));
    cfg::FreeBodyStartupState state{.body_name = "axle", .track_station_meters = 5.0};
    state.vertical_offset_in_local_track_frame_meters = -axle_height;
    state.rotation_local_track_from_body = Eigen::AngleAxisd(0.7, Vector3d::UnitY());
    block.free_bodies.push_back(state);
    block.contact = cfg::VehicleContactDeclaration{
        .carriers = {{"carrier", "axle"}},
        .interfaces = {{"left_wheel", "carrier", "axle", WheelSide::kLeft, {}},
                       {"right_wheel", "carrier", "axle", WheelSide::kRight, {}}}};
    input.contact = LibraryVehicle(root, "gz18").contact;
    return input;
}

inline double Weight(const cfg::VehicleDefinition& mechanics) {
    double mass = 0.0;
    for (const auto& body : mechanics.rigid_bodies) mass += body.mass_kilograms;
    return mass * kGravity;
}

inline double Weight(const cfg::MechanicalAssemblyInput& input) {
    double weight = 0.0;
    for (const auto& block : input.blocks) weight += Weight(block.mechanics);
    return weight;
}

// Adds a load to a body, to the side of its mass centre.
inline void AddLoad(cfg::MechanicalAssemblyInput& input, const std::string& body_name, double mass,
                    double to_the_side) {
    for (auto& block : input.blocks)
        for (auto& body : block.mechanics.rigid_bodies)
            if (body.name == body_name) {
                body.mass_kilograms += mass;
                body.center_of_mass_in_body_frame_meters.y() +=
                    mass / body.mass_kilograms * to_the_side;
            }
}

inline const cfg::FreeBodyStartupState& OnTrack(const cfg::MechanicalAssemblyInput& input,
                                                const std::string& body_name) {
    for (const auto& placed : input.blocks.front().free_bodies)
        if (const auto& body = std::get<cfg::FreeBodyStartupState>(placed);
            body.body_name == body_name)
            return body;
    throw std::logic_error("no body " + body_name);
}

// The contact, evaluated once more in the state of `context`, has to confirm the
// load that `input` states for every wheel.
inline void ExpectWheelLoads(const cfg::AssembledVehicleSystem& assembled,
                             system_assembly::SystemRuntimeContext& context,
                             const cfg::MechanicalAssemblyInput& input, const std::string& name) {
    const auto* contact = assembled.wheel_rail_contact_force_plan();
    if (!contact) return;
    const auto& system = assembled.system();
    const auto multibody = system.GetMultibodyComponentView(context, system.multibody_component());
    const auto count = static_cast<std::size_t>(contact->interface_count());
    std::vector<multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<forces::WheelRailContactInterfaceObservation> seen(count);
    contact->CalcAppliedForcesAndObservations(
        multibody.context(), *contact->CreateWorkspace(),
        context.wheel_rail_projection_station_hints_meters(),
        context.nominal_rail_offsets_meters(), wrenches, seen);
    std::map<std::string, cfg::WheelPairTargetSupportForces> stated;
    for (const auto& block : input.blocks)
        for (const auto& pair : block.wheel_pair_target_support_forces)
            stated[cfg::SolverObjectName(pair.station_reference_body_name)] = pair;
    std::map<std::string, std::string> body_of_carrier;
    for (int i = 0; i < contact->carrier_count(); ++i)
        body_of_carrier[contact->carrier_definition(i).carrier_name] =
            contact->carrier_definition(i).body_name;
    for (std::size_t i = 0; i < count; ++i) {
        const auto& wheel = contact->interface_definition(static_cast<int>(i));
        const auto& pair = stated[body_of_carrier.at(wheel.carrier_name)];
        ExpectNear(wheel.side == wheel_rail_contact::WheelSide::kLeft
                       ? pair.left_support_force_newtons
                       : pair.right_support_force_newtons,
                   seen[i].vertical_support_force_on_wheel_newtons, 1e-9 * Weight(input),
                   name + ": the load of " + wheel.interface_name);
    }
}

}  // namespace orvd::test
