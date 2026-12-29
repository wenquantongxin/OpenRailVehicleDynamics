// How a rail vehicle starts to run, as SIMPACK starts a solver: in the stated state the rails
// are shifted for the target loads, and the vehicle is given its speed, every axle turning at
// the radius of the contact of its wheel declared last. GZ18 and IRW against the start-up states
// of their SIMPACK models, a start from rest, on irregular rails and at twice the speed, what
// the speed carries along and what it leaves alone, a consist, and what is refused.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::SolveRunningStart;

constexpr double kSpeed = 60.0 / 3.6;  // of the library's start-up states

const Vector3d& Velocity(const cfg::FreeBodyStartupState& body) {
    return body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second;
}
const Vector3d& Turning(const cfg::FreeBodyStartupState& body) {
    return body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second;
}

// Every position and rotation stays as stated, and so do the target loads and nominal forces.
void ExpectPoseKept(const cfg::MechanicalAssemblyInput& start,
                    const cfg::MechanicalAssemblyInput& stated, const std::string& name) {
    for (std::size_t b = 0; b < stated.blocks.size(); ++b) {
        const auto& found = start.blocks[b];
        const auto& given = stated.blocks[b];
        for (std::size_t i = 0; i < given.free_bodies.size(); ++i) {
            if (const auto* body = std::get_if<cfg::FreeBodyStartupState>(&given.free_bodies[i])) {
                const auto& kept = std::get<cfg::FreeBodyStartupState>(found.free_bodies[i]);
                Expect(kept.track_station_meters == body->track_station_meters &&
                           kept.lateral_offset_in_local_track_frame_meters ==
                               body->lateral_offset_in_local_track_frame_meters &&
                           kept.vertical_offset_in_local_track_frame_meters ==
                               body->vertical_offset_in_local_track_frame_meters &&
                           kept.rotation_local_track_from_body.coeffs() ==
                               body->rotation_local_track_from_body.coeffs(),
                       name + ": " + body->body_name + " stays where it stands");
            } else {
                const auto& world = std::get<cfg::WorldBodyInitialState>(given.free_bodies[i]);
                const auto& kept = std::get<cfg::WorldBodyInitialState>(found.free_bodies[i]);
                Expect(kept.world_pose.position_meters == world.world_pose.position_meters &&
                           kept.world_pose.rotation_reference_from_body.coeffs() ==
                               world.world_pose.rotation_reference_from_body.coeffs(),
                       name + ": " + world.world_pose.body_name + " stays where it stands");
            }
        }
        for (std::size_t i = 0; i < given.revolute_joints.size(); ++i)
            Expect(found.revolute_joints[i].position_radians ==
                       given.revolute_joints[i].position_radians,
                   name + ": " + given.revolute_joints[i].joint_name + " keeps its angle");
        Expect(found.wheel_pair_target_support_forces == given.wheel_pair_target_support_forces &&
                   found.translational_spring_dampers == given.translational_spring_dampers,
               name + ": the target loads and nominal forces stay");
    }
}

// Assembled for a run, every wheel carries its target load.
void ExpectCarried(const cfg::MechanicalAssemblyInput& start, const std::string& name) {
    const auto scene = cfg::AssembleMechanicalSystem(start);
    ExpectWheelLoads(*scene.vehicle_system, *scene.initial_context, start, name);
}

auto ObserveContacts(const cfg::MechanicalAssemblyInput& start) {
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto* contact = assembled.wheel_rail_contact_force_plan();
    const auto count = static_cast<std::size_t>(contact->interface_count());
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> seen(count);
    contact->CalcAppliedForcesAndObservations(
        system.GetMultibodyComponentView(*scene.initial_context, system.multibody_component())
            .context(),
        *contact->CreateWorkspace(),
        scene.initial_context->wheel_rail_projection_station_hints_meters(),
        scene.initial_context->nominal_rail_offsets_meters(), wrenches, seen);
    return seen;
}

// Both vehicles start at their stored poses. Verify rolling at the actual
// contact point of each wheel, including independently turning wheels.
void CheckAgainstStoredStates(const std::filesystem::path& root) {
    for (const auto* vehicle : {"gz18", "irw"}) {
        const std::string name(vehicle);
        const auto stored = LibraryVehicle(root, vehicle);
        const auto start = SolveRunningStart(stored, kSpeed);
        ExpectPoseKept(start, stored, name);
        for (const auto& placed : stored.blocks.front().free_bodies) {
            const auto& expected = std::get<cfg::FreeBodyStartupState>(placed);
            const auto& found = OnTrack(start, expected.body_name);
            const std::string body = name + ": " + expected.body_name;
            ExpectNear((Velocity(found) - Velocity(expected)).norm(), 0.0, 1e-9, body + " in speed");
            ExpectNear((Turning(found) - Turning(expected)).norm(), 0.0, 1e-11, body + " in turning");
        }
        if (name == "gz18") {
            // SIMPACK Vehicle Globals at 60 km/h with the wheels already rolling.
            constexpr double spin = 39.657271523577904;
            for (const auto& joint : start.blocks.front().revolute_joints)
                ExpectNear(joint.angular_rate_radians_per_second, spin, 1e-7,
                           "axlebox counter-rotation at " + joint.joint_name);
        }
        ExpectCarried(start, name);
        for (const auto& wheel : ObserveContacts(start)) {
            Expect(wheel.contact_patch_count == 1, "one patch per wheel at the level start");
            ExpectNear(wheel.patches[0].longitudinal_creepage, 0.0, 1e-13,
                       name + ": each wheel rolls at its rail reference point");
        }
    }
}

// 0.2 s are more than a turn of the wheels. Started from its stored state, GZ18 may not stir
// in them, and what the wheels' angle could excite would show.
void CheckSteadyRun(const std::filesystem::path& root) {
    const auto start = SolveRunningStart(LibraryVehicle(root, "gz18"), kSpeed);
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    auto& context = *scene.initial_context;
    const auto positions = [&] {
        const auto multibody =
            system.GetMultibodyComponentView(context, system.multibody_component());
        std::vector<orvd::multibody_model::RigidPose> poses;
        for (const auto& placed : start.blocks.front().free_bodies)
            poses.push_back(model.CalcPoseInWorld(
                multibody.context(),
                model.GetRigidBodyByName(std::get<cfg::FreeBodyStartupState>(placed).body_name)));
        return poses;
    };
    const auto before = positions();
    orvd::integrators::SystemContinuousStateAdvancer(
        system, assembled.compiled_plan(), context,
        orvd::integrators::SystemIntegrationConfiguration{
            orvd::integrators::Radau5Configuration{{
                1e-9, Eigen::VectorXd::Constant(system.continuous_state_size(), 1e-10)}}},
        orvd::integrators::NoCallTimeAppliedForces{})
        .AdvanceTo(0.2);
    const auto after = positions();
    const Vector3d moved = after.front().translation() - before.front().translation();
    ExpectNear(moved.x(), 0.2 * kSpeed, 1e-6, "gz18 runs on");
    for (std::size_t i = 0; i < before.size(); ++i) {
        const auto& name =
            std::get<cfg::FreeBodyStartupState>(start.blocks.front().free_bodies[i]).body_name;
        ExpectNear((after[i].translation() - before[i].translation() - moved).norm(), 0.0, 1e-8,
                   "gz18 keeps its shape at " + name);
        ExpectNear((after[i].rotation().col(1) - before[i].rotation().col(1)).norm(), 0.0, 1e-8,
                   "gz18 keeps its direction at " + name);
    }
}

// Where the two wheels of an axle roll at different radii, the wheel declared last sets its
// speed, as in SIMPACK: that wheel rolls without longitudinal creep, the other one does not.
void CheckSetByLastDeclared(const std::filesystem::path& root) {
    auto uneven = LibraryVehicle(root, "gz18");
    auto& pair = uneven.blocks.front().wheel_pair_target_support_forces.front();
    pair.left_support_force_newtons -= 10500.0;
    pair.right_support_force_newtons += 10500.0;
    for (const bool left_last : {false, true}) {
        auto input = uneven;
        auto& interfaces = input.blocks.front().contact->interfaces;
        Expect(interfaces[0].carrier_name == pair.station_reference_body_name &&
                   interfaces[1].carrier_name == pair.station_reference_body_name,
               "the first two interfaces are not those of the changed wheel pair");
        if (left_last) std::swap(interfaces[0], interfaces[1]);
        const auto start = SolveRunningStart(input, kSpeed);
        const auto seen = ObserveContacts(start);
        const std::string order = left_last ? "right, left" : "left, right";
        ExpectNear(seen[1].patches[0].longitudinal_creepage, 0.0, 1e-9,
                   "declared " + order + ", the last wheel rolls");
        Expect(std::abs(seen[0].patches[0].longitudinal_creepage) > 1e-7,
               "declared " + order + ", the first wheel of unequal radius creeps");
    }
}

// From the same state, twice the speed turns every wheel twice as fast: the rails are shifted
// in the stated state, before the speed is given.
void CheckTwiceTheSpeed(const std::filesystem::path& root) {
    const auto stored = LibraryVehicle(root, "gz18");
    const auto once = SolveRunningStart(stored, kSpeed);
    const auto twice = SolveRunningStart(stored, 2.0 * kSpeed);
    for (const auto& placed : stored.blocks.front().free_bodies) {
        const auto& name = std::get<cfg::FreeBodyStartupState>(placed).body_name;
        const auto& slow = OnTrack(once, name);
        const auto& fast = OnTrack(twice, name);
        Expect(Velocity(fast) == 2.0 * Velocity(slow) && Turning(fast) == 2.0 * Turning(slow),
               "gz18 at twice the speed: " + name + " moves twice as fast");
    }
}

// GZ18 drawn at rest, with the loads of the library.
cfg::MechanicalAssemblyInput DraftWithLoads(const std::filesystem::path& root) {
    auto draft = StandingDraft(root, "gz18");
    draft.blocks.front().wheel_pair_target_support_forces =
        LibraryVehicle(root, "gz18").blocks.front().wheel_pair_target_support_forces;
    return draft;
}

// Drawn at rest, GZ18 starts as SIMPACK starts a model at rest: its rails are shifted at rest,
// where no creep tilts the contact forces, and then it is given its speed. Its wheels then turn
// faster than when it starts rolling, by as much as SIMPACK's do: 2.2117e-5 rad/s, from
// 39.657271524 to 39.657293640 rad/s.
void CheckFromRest(const std::filesystem::path& root) {
    const auto stored = LibraryVehicle(root, "gz18");
    const auto draft = DraftWithLoads(root);
    const auto start = SolveRunningStart(draft, kSpeed);
    ExpectPoseKept(start, draft, "gz18 from rest");
    for (const auto& placed : stored.blocks.front().free_bodies) {
        const auto& expected = std::get<cfg::FreeBodyStartupState>(placed);
        const auto& found = OnTrack(start, expected.body_name);
        ExpectNear((Velocity(found) - Velocity(expected)).norm(), 0.0, 1e-9,
                   "gz18 from rest: " + expected.body_name + " in speed");
        if (expected.body_name.ends_with("wheelset"))
            ExpectNear(Turning(found).y() - Turning(expected).y(), -2.2117e-5, 1e-7,
                       "gz18 from rest: " + expected.body_name + " turns as in SIMPACK");
    }
    ExpectCarried(start, "gz18 from rest");
}

// Where the vehicle stands on irregular rails, the rails are shifted for the loads there:
// every wheel carries its load, and the wheels turn otherwise than on smooth rails.
void CheckIrregularRails(const std::filesystem::path& root) {
    auto smooth = LibraryVehicle(root, "gz18");
    // The leading wheels where AAR6 fades in; further in, its rails lie millimetres off.
    for (auto& placed : smooth.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(placed).track_station_meters += 50.0;
    auto irregular = smooth;
    irregular.track->irregularity = std::make_shared<const orvd::wheel_rail_contact::TrackIrregularityField>(
        cfg::LoadTrackIrregularityFieldFromDataRoot(root, "aar6_irregularity"));
    const auto on_smooth = SolveRunningStart(smooth, kSpeed);
    const auto on_irregular = SolveRunningStart(irregular, kSpeed);
    ExpectPoseKept(on_irregular, irregular, "gz18 on irregular rails");
    ExpectCarried(on_irregular, "gz18 on irregular rails");
    Expect(Turning(OnTrack(on_irregular, "front_leading_wheelset")) !=
               Turning(OnTrack(on_smooth, "front_leading_wheelset")),
           "the irregular rails did not take part");
}

// The same start, as another vehicle has it: in the same pose, with the same velocities.
void ExpectSameStart(const cfg::MechanicalAssemblyInput& other,
                     const cfg::MechanicalAssemblyInput& start, double tolerance,
                     const std::string& name) {
    for (const auto& placed : start.blocks.front().free_bodies) {
        const auto& body = std::get<cfg::FreeBodyStartupState>(placed);
        const auto& found = OnTrack(other, body.body_name);
        const std::string where = name + ": " + body.body_name;
        ExpectNear((Velocity(found) - Velocity(body)).norm(), 0.0, tolerance, where + " in speed");
        ExpectNear((Turning(found) - Turning(body)).norm(), 0.0, tolerance, where + " in turning");
    }
}

// A disc welded to a wheelset is part of it, wherever its origin lies and whichever
// of the two the weld names first.
void CheckWeldedToWheel(const std::filesystem::path& root) {
    const auto drawn = DraftWithLoads(root);
    const Vector3d offset(0.2, 0.0, -0.1);
    const auto disc = Body("disc", 100.0, -offset, false);
    auto whole = drawn;
    for (auto& body : whole.blocks.front().mechanics.rigid_bodies)
        if (body.name == "front_leading_wheelset") {
            body.mass_kilograms += disc.mass_kilograms;
            body.inertia_moments_about_center_of_mass_kilogram_square_meters +=
                disc.inertia_moments_about_center_of_mass_kilogram_square_meters;
        }
    const auto expected = SolveRunningStart(whole, kSpeed);
    for (const bool disc_first : {false, true}) {
        auto welded = drawn;
        auto& mechanics = welded.blocks.front().mechanics;
        mechanics.rigid_bodies.push_back(disc);
        mechanics.fixed_frames.push_back({"seat", "front_leading_wheelset", offset});
        mechanics.weld_joints.push_back(
            {"weld", disc_first ? "disc" : "seat", disc_first ? "seat" : "disc"});
        ExpectSameStart(SolveRunningStart(welded, kSpeed), expected, 1e-10,
                        "gz18 with a disc welded to a wheelset");
    }

    // The same disc held by a constraint. Its origin travels around the axle.
    auto held = drawn;
    auto& block = held.blocks.front();
    block.mechanics.rigid_bodies.push_back(Body("disc", 100.0, -offset));
    block.mechanics.fixed_frames.push_back({"seat", "front_leading_wheelset", offset});
    block.mechanics.frame_pair_constraints.push_back(
        {.name = "hold",
         .first_frame_name = "seat",
         .second_frame_name = "disc",
         .held_rotation = orvd::multibody_constraints::HeldRotation::kEverything});
    auto placed = OnTrack(held, "front_leading_wheelset");
    placed.body_name = "disc";
    placed.track_station_meters += offset.x();
    placed.vertical_offset_in_local_track_frame_meters += offset.z();
    block.free_bodies.push_back(placed);
    const auto start = SolveRunningStart(held, kSpeed);
    ExpectSameStart(start, expected, 1e-10, "gz18 with a disc held to a wheelset");
    const auto axle = OnTrack(start, "front_leading_wheelset");
    const auto carried = OnTrack(start, "disc");
    ExpectNear((Turning(carried) - Turning(axle)).norm(), 0.0, 1e-10, "the disc turns with it");
    ExpectNear((Velocity(carried) - Velocity(axle) - Turning(axle).cross(offset)).norm(), 0.0,
               1e-10, "the disc's origin goes around");
}

// A body in a bearing of another one, drawn turned in it by `angle`.
void AddInBearing(cfg::MechanicalAssemblyBlock& vehicle, const std::string& name, double mass,
                  const std::string& carrier, const Vector3d& axis, double angle = 0.0,
                  double rate = 0.0) {
    const std::string bearing = name + "_bearing";
    vehicle.mechanics.rigid_bodies.push_back(Body(name, mass, Vector3d::Zero(), false));
    vehicle.mechanics.revolute_joints.push_back({bearing, carrier, name, axis});
    vehicle.revolute_joints.push_back({bearing, angle, rate});
}

// Separate a ring from the wheelset without changing its total mass or inertia.
// Only the springs make the initially stationary ring turn with it.
void CheckElasticDrive(const std::filesystem::path& root) {
    const auto stored = LibraryVehicle(root, "gz18");
    auto input = stored;
    auto& block = input.blocks.front();
    auto& parts = block.mechanics;
    const std::string axle = "front_leading_wheelset";
    AddInBearing(block, "ring", 50.0, axle, Vector3d::UnitY(), 0.0,
                 -Turning(OnTrack(stored, axle)).y());
    const auto& ring = parts.rigid_bodies.back();
    for (auto& body : parts.rigid_bodies)
        if (body.name == axle) {
            body.mass_kilograms -= ring.mass_kilograms;
            body.inertia_moments_about_center_of_mass_kilogram_square_meters -=
                ring.inertia_moments_about_center_of_mass_kilogram_square_meters;
        }
    for (const double z : {-0.3, 0.3}) {
        const std::string end = z < 0 ? "_top" : "_bottom";
        parts.fixed_frames.push_back({"hub" + end, axle, {0.0, 0.0, z}});
        parts.fixed_frames.push_back({"ring" + end, "ring", {0.0, 0.0, z}});
        parts.force_elements.translational_spring_dampers.push_back(
            {.name = "rubber" + end,
             .reference_frame_name = "hub" + end,
             .opposite_frame_name = "ring" + end,
             .parameters = {.stiffness_newtons_per_meter = {1e6, 0.0, 1e6}}});
        block.translational_spring_dampers.push_back({"rubber" + end, Vector3d::Zero()});
    }
    auto start = input;
    for (int i = 0; i < 3; ++i) {
        start = SolveRunningStart(start, kSpeed);
        ExpectSameStart(start, stored, 1e-9, "gz18 with a spring-driven ring");
        ExpectNear(start.blocks.front().revolute_joints.back().angular_rate_radians_per_second,
                   0.0, 1e-10, "the ring turns with the axle each time");
    }
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    const int angle = model.GetJointPositionRange(model.GetJointByName("ring_bearing")).start();
    orvd::integrators::SystemContinuousStateAdvancer advance(
        system, assembled.compiled_plan(), *scene.initial_context,
        orvd::integrators::SystemIntegrationConfiguration{orvd::integrators::Radau5Configuration{{
            1e-7, Eigen::VectorXd::Constant(system.continuous_state_size(), 1e-8)}}},
        orvd::integrators::NoCallTimeAppliedForces{});
    for (double time : {0.01, 0.05, 0.1}) {
        advance.AdvanceTo(time);
        ExpectNear(scene.initial_context->generalized_positions()[angle], 0.0, 1e-6,
                   "the ring stays with the axle");
    }
}

// Unequal wheel loads give different rolling radii. One motor ties the two front
// axles together. Cross braces between the rear axle boxes leave their wheels free.
void CheckCommonDrive(const std::filesystem::path& root) {
    auto input = LibraryVehicle(root, "gz18");
    auto& block = input.blocks.front();
    double shift = 0.0;
    for (auto& pair : block.wheel_pair_target_support_forces) {
        shift += 3000.0;
        pair.left_support_force_newtons -= shift;
        pair.right_support_force_newtons += shift;
    }
    // Turn the rear axles slightly out of square, with the boxes still upright.
    double angle = 2.5;
    for (auto& placed : block.free_bodies) {
        auto& body = std::get<cfg::FreeBodyStartupState>(placed);
        if (!body.body_name.starts_with("rear_") || !body.body_name.ends_with("_wheelset"))
            continue;
        angle += 0.9;
        body.rotation_local_track_from_body =
            Eigen::AngleAxisd(4.4e-4 * angle, Vector3d::UnitZ()) *
            Eigen::AngleAxisd(2e-5 * angle, Vector3d::UnitX()) *
            Eigen::AngleAxisd(angle, Vector3d::UnitY()) * body.rotation_local_track_from_body;
        const auto end = body.body_name.substr(0, body.body_name.find("_wheelset"));
        for (auto& joint : block.revolute_joints)
            if (joint.joint_name.starts_with(end)) joint.position_radians -= angle;
    }
    const auto plain = SolveRunningStart(input, kSpeed);
    const auto scene = cfg::AssembleMechanicalSystem(input);
    const auto& model = scene.vehicle_system->model();
    const auto& system = scene.vehicle_system->system();
    const auto view =
        system.GetMultibodyComponentView(*scene.initial_context, system.multibody_component());
    const auto eye = [&](const std::string& box, const Vector3d& offset) -> Vector3d {
        block.mechanics.fixed_frames.push_back({box + "_eye", box, offset});
        const auto pose = model.CalcPoseInWorld(view.context(), model.GetRigidBodyByName(box));
        return pose.translation() + pose.rotation() * offset;
    };
    std::size_t order = 0;
    for (const std::string side : {"right", "left"}) {
        const std::string one = "rear_leading_" + side + "_axlebox_carrier";
        const std::string two = side == "right" ? "rear_trailing_left_axlebox_carrier"
                                                 : "rear_trailing_right_axlebox_carrier";
        const Vector3d a = eye(one, {-0.2, 0.013, 0.07}), b = eye(two, {0.21, -0.017, 0.09});
        block.mechanics.distance_constraints.push_back({.name = one + "_brace",
                                                        .first_frame_name = one + "_eye",
                                                        .second_frame_name = two + "_eye",
                                                        .distance_meters = (a - b).norm(),
                                                        .constraint_order = order++});
    }
    AddInBearing(block, "rotor", 200.0, "front_bogie_frame", Vector3d::UnitY());
    for (const std::string axle : {"front_leading", "front_trailing"})
        block.mechanics.coordinate_couplings.push_back(
            {.name = axle + "_gear",
             .terms = {{"rotor_bearing", 1.0}, {axle + "_right_axlebox_carrier_pivot", 5.0}},
             .constraint_order = order++});
    const auto start = SolveRunningStart(input, kSpeed);
    const auto& joints = start.blocks.front().revolute_joints;
    const double common = Turning(OnTrack(plain, "front_trailing_wheelset")).y();
    for (const std::string axle : {"front_leading", "front_trailing"}) {
        ExpectNear(Turning(OnTrack(start, axle + "_wheelset")).y(), common, 1e-10, axle);
        for (const auto& joint : joints)
            if (joint.joint_name.starts_with(axle) && joint.joint_name.ends_with("_carrier_pivot"))
                ExpectNear(joint.angular_rate_radians_per_second, -common, 1e-10, joint.joint_name);
    }
    ExpectNear(joints.back().angular_rate_radians_per_second, 5.0 * common, 1e-10, "motor");
    for (const std::string axle : {"rear_leading_wheelset", "rear_trailing_wheelset"})
        ExpectNear(Turning(OnTrack(start, axle)).y(), Turning(OnTrack(plain, axle)).y(), 1e-10,
                   axle + " stays independent");
}

// A wheelset of which the right wheel turns on the axle by itself. Wheels of one size
// run alike, so that it does not turn against the axle.
void CheckOneIndependentWheel(const std::filesystem::path& root) {
    auto input = DraftWithLoads(root);
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "wheel", 300.0, "front_leading_wheelset", -Vector3d::UnitY());
    for (auto& interface : vehicle.contact->interfaces)
        if (interface.interface_name == "front_leading_wheelset.right") {
            interface.wheel_body_name = "wheel";
            interface.independent_wheel_revolute_joint_name = "wheel_bearing";
        }
    const auto start = SolveRunningStart(input, kSpeed);
    ExpectNear(start.blocks.front().revolute_joints.back().angular_rate_radians_per_second, 0.0,
               1e-8, "the independent wheel turns like the axle");
}

// What a wheelset carries by a joint that cannot undo its turning turns along: the cross
// of a universal joint, and the shaft behind it.
void CheckCarriedByWheel(const std::filesystem::path& root) {
    auto input = DraftWithLoads(root);
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "cross", 20.0, "front_leading_wheelset", Vector3d::UnitX());
    AddInBearing(vehicle, "shaft", 20.0, "cross", Vector3d::UnitZ());
    const auto start = SolveRunningStart(input, kSpeed);
    const auto& rates = start.blocks.front().revolute_joints;
    for (std::size_t i = rates.size() - 2; i < rates.size(); ++i)
        ExpectNear(rates[i].angular_rate_radians_per_second, 0.0, 1e-9,
                   "the universal joint turns along: " + rates[i].joint_name);
}

// A bearing drawn askew on the axle stays so. The box in it keeps from turning what its axis
// can take of the axle's turning in that pose.
void CheckBoxInAskewBearing(const std::filesystem::path& root) {
    constexpr double askew = 0.1;
    auto input = DraftWithLoads(root);
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "seat", 20.0, "front_leading_wheelset", Vector3d::UnitX(), askew);
    AddInBearing(vehicle, "box", 20.0, "seat", Vector3d::UnitY());
    const auto start = SolveRunningStart(input, kSpeed);
    ExpectPoseKept(start, input, "gz18 with an askew bearing");
    ExpectNear(Turning(OnTrack(start, "front_leading_wheelset")).y() * std::cos(askew) +
                   start.blocks.front().revolute_joints.back().angular_rate_radians_per_second,
               0.0, 1e-9, "the box keeps from turning");
}

// Neither the speed of the vehicle nor its grade reaches what neither runs on the track nor
// rolls on it: a rotor in the bogie, a ring that a wheelset turns in, and a stone on the ground.
void CheckOtherMotions(const std::filesystem::path& root) {
    constexpr double turning = 30.0;
    auto input = DraftWithLoads(root);
    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, -0.005}}, {}};
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "rotor", 50.0, "front_bogie_frame", Vector3d::UnitY(), 0.0, turning);
    AddInBearing(vehicle, "ring", 50.0, "front_leading_wheelset", Vector3d::UnitY(), 0.0, turning);
    auto& ground = AddInstance(input, "ground");
    ground.mechanics.rigid_bodies.push_back(Body("ground/stone", 50.0, Vector3d::Zero()));
    ground.free_bodies.push_back(AtWorld("ground/stone", {0.0, 3.0, 0.0}));
    ground.mechanics.fixed_frames.push_back({"ground/foot", "world", {0.0, 3.0, 0.0}});
    ground.mechanics.force_elements.translational_spring_dampers.push_back(
        VerticalSpring("ground/spring", "ground/stone", "ground/foot"));
    ground.translational_spring_dampers.push_back(
        {"ground/spring", {0.0, 0.0, -50.0 * kGravity}});

    // The second speed is set in the state that the first one gave.
    auto start = input;
    for (const double speed : {kSpeed, 2.0 * kSpeed}) {
        start = SolveRunningStart(start, speed);
        ExpectPoseKept(start, input, "gz18 on a grade");
        const auto& rates = start.blocks.front().revolute_joints;
        ExpectNear(rates[rates.size() - 2].angular_rate_radians_per_second, turning, 1e-12,
                   "the rotor goes on as stated");
        ExpectNear(Turning(OnTrack(start, "front_leading_wheelset")).y() +
                       rates.back().angular_rate_radians_per_second,
                   turning, 1e-9, "the ring goes on as stated");
        ExpectNear(std::get<cfg::WorldBodyInitialState>(start.blocks.back().free_bodies.front())
                       .origin_velocity_in_world_meters_per_second.norm(),
                   0.0, 1e-12, "the stone stays where it is");
    }
}

// Three cars, the middle one loaded to the side after the library's preload: they stay where
// they stand and every wheel carries its load.
void CheckConsist(const std::filesystem::path& root) {
    const auto consist = orvd::vehicle_project::ReadProjectDocument(
        root / "vehicle_library/gz18/consists/three_car.json", {});
    auto single = LibraryVehicle(root, "gz18");
    auto input = orvd::vehicle_project::ResolveProjectAssemblyInput(
        consist.model, kGravity, std::move(single.track), std::move(single.contact));
    AddLoad(input, "car_2/carbody", 12000.0, 0.3);
    const auto start = SolveRunningStart(input, kSpeed);
    ExpectPoseKept(start, input, "consist");
    ExpectCarried(start, "consist");
}

// A wheelset pulls a series spring-damper away from a post beside the track or pushes it
// towards one. The force is that of the damper at this speed, 10 N s/m up to a knee at 100 N
// and 3 N s/m beyond it.
void CheckWorkedSeriesElements(const std::filesystem::path& root) {
    constexpr double damping = 10.0, knee = 100.0, beyond = 3.0, stiffness = 1e6;
    constexpr double mass = 1500.0;
    const auto wheelset_and_post = [&](double ahead) {
        auto input = Wheelset(root, mass, 0.0, 0.42);
        input.blocks.front().wheel_pair_target_support_forces = {
            {"axle", 0.5 * mass * kGravity, 0.5 * mass * kGravity}};
        input.blocks.front().mechanics.fixed_frames.push_back(
            {"post", "world", {5.0 + ahead, 0.0, -0.42}});
        return input;
    };
    auto along = wheelset_and_post(0.0);
    along.blocks.front().mechanics.force_elements.series_spring_viscous_dampers.push_back(
        {"drag", "post", "axle", "longitudinal", {stiffness, damping}});
    const auto start = SolveRunningStart(along, kSpeed);
    ExpectNear(start.blocks.front()
                   .series_spring_viscous_dampers.front()
                   .reference_end_axial_force_newtons,
               damping * kSpeed, 1e-9, "the force of a series spring-damper");
    for (const double ahead : {-10.0, 10.0})
        for (const double speed : {0.5 * knee / damping, kSpeed}) {
            auto between = wheelset_and_post(ahead);
            auto& mechanics = between.blocks.front().mechanics;
            mechanics.force_elements.point_to_point_series_spring_bilinear_dampers.push_back(
                {"drag", "post", "axle", {stiffness, damping, knee, beyond}});
            const auto found = SolveRunningStart(between, speed);
            const double pull =
                speed < knee / damping ? damping * speed : knee + beyond * (speed - knee / damping);
            ExpectNear(found.blocks.front()
                           .point_to_point_series_spring_bilinear_dampers.front()
                           .reference_end_axial_force_newtons,
                       std::copysign(pull, -ahead), 1e-9, "the force of a bilinear series damper");
        }
}

void CheckRefusals(const std::filesystem::path& root) {
    const auto refusal = [](const cfg::MechanicalAssemblyInput& vehicle, double speed = kSpeed) {
        return RefusalOf<std::exception>([&] { (void)SolveRunningStart(vehicle, speed); });
    };
    const auto gz18 = LibraryVehicle(root, "gz18");
    Expect(refusal(gz18, 0.0).contains("positive speed") &&
               refusal(gz18, std::numeric_limits<double>::quiet_NaN()).contains("positive speed"),
           "a vehicle has to move");
    auto curved = gz18;
    curved.track->geometry = cfg::LoadTrackGeometryRecordFromJsonFile(
        root / "track_library/geometries/r300_centerline_superelevation_1100m.json");
    for (auto& body : curved.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(body).track_station_meters += 300.0;
    Expect(refusal(curved).contains("one direction, grade and superelevation"),
           "a curve is refused");
    auto twisted = gz18;
    twisted.track->geometry.superelevation_profile = {
        {cfg::HermiteCubicBlendSegment{2000.0, 0.0, 0.1}}, {}};
    for (auto& body : twisted.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(body).track_station_meters += 1000.0;
    Expect(refusal(twisted).contains("one direction, grade and superelevation"),
           "a straight superelevation ramp is refused");
    auto unstated = gz18;
    auto& nominal_forces = unstated.blocks.front().translational_spring_dampers;
    const std::string spring = nominal_forces.back().element_name;
    nominal_forces.pop_back();
    Expect(refusal(unstated).contains("'" + spring + "'"),
           "an element without a nominal force is refused by name");
    Expect(refusal(StandingDraft(root, "gz18")).contains("wheel-pair target support force"),
           "a vehicle without target loads is refused");
    auto beside = gz18;
    for (auto& body : beside.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(body).lateral_offset_in_local_track_frame_meters += 1.0;
    Expect(refusal(beside).contains("which do not reach the target"),
           "a vehicle beside its track carries nothing within the rail offsets SIMPACK admits");
    const auto block = BlockOnSprings(400.0, Vector3d::Zero(), {Vector3d::Zero()});
    Expect(refusal(block).contains("wheels on rails"), "a body without wheels is refused");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_running_start DATA_ROOT\n");
        return 2;
    }
    CheckAgainstStoredStates(argv[1]);
    CheckSteadyRun(argv[1]);
    CheckSetByLastDeclared(argv[1]);
    CheckTwiceTheSpeed(argv[1]);
    CheckFromRest(argv[1]);
    CheckIrregularRails(argv[1]);
    CheckWeldedToWheel(argv[1]);
    CheckCommonDrive(argv[1]);
    CheckElasticDrive(argv[1]);
    CheckOneIndependentWheel(argv[1]);
    CheckCarriedByWheel(argv[1]);
    CheckBoxInAskewBearing(argv[1]);
    CheckOtherMotions(argv[1]);
    CheckConsist(argv[1]);
    CheckWorkedSeriesElements(argv[1]);
    CheckRefusals(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS running start\n");
    return 0;
}
