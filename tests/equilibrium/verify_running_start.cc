// How a rail vehicle starts to run freely: GZ18 and IRW against the start-up
// states of their SIMPACK models, an unevenly loaded GZ18 that is then integrated,
// a consist, a grade to roll down, and what the speed of the vehicle leaves alone.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/equilibrium/solution_not_found.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::SolveRunningStart;

constexpr double kSpeed = 60.0 / 3.6;  // of the library's start-up states

// Where a body stands beside the track, how it is turned, and how it moves.
double Across(const cfg::FreeBodyStartupState& body) {
    return body.lateral_offset_in_local_track_frame_meters;
}
double Height(const cfg::FreeBodyStartupState& body) {
    return body.vertical_offset_in_local_track_frame_meters;
}
const Vector3d& Velocity(const cfg::FreeBodyStartupState& body) {
    return body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second;
}
const Vector3d& Turning(const cfg::FreeBodyStartupState& body) {
    return body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second;
}

// Starts the vehicle as the solver returned it. One change of all speeds in
// proportion to them has to satisfy every equation of motion, and the contact has
// to confirm the loads. Returns that change in 1/s.
double ExpectFreeRun(const cfg::MechanicalAssemblyInput& start, const std::string& name,
                     double speed = kSpeed) {
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const int nq = assembled.model().num_generalized_positions();
    const int nv = assembled.model().num_generalized_velocities();
    Eigen::VectorXd state(system.continuous_state_size()), rates(state.size());
    system.CopyContinuousState(*scene.initial_context, state);
    assembled.compiled_plan().CalcStateTimeDerivatives(*scene.initial_context, rates);
    Eigen::MatrixXd mass(nv, nv);
    assembled.model().CalcGeneralizedMassMatrix(
        system.GetMultibodyComponentView(*scene.initial_context, system.multibody_component())
            .context(),
        mass);
    const Eigen::VectorXd velocities = state.segment(nq, nv);
    const Eigen::VectorXd momenta = mass * velocities, forces = mass * rates.segment(nq, nv);
    const double tolerance = 1e-8 * Weight(start);
    double lowest = -std::numeric_limits<double>::infinity(), highest = -lowest;
    for (int i = 0; i < nv; ++i) {
        if (momenta[i] == 0.0) {
            ExpectNear(forces[i], 0.0, tolerance, name + ": a body at rest stays so");
            continue;
        }
        // The changes this equation allows.
        const double change = forces[i] / momenta[i], spread = tolerance / std::abs(momenta[i]);
        lowest = std::max(lowest, change - spread);
        highest = std::min(highest, change + spread);
    }
    Expect(lowest <= highest, name + ": all speeds change in one proportion");
    ExpectNear(rates.tail(state.size() - nq - nv).lpNorm<Eigen::Infinity>(), 0.0,
               tolerance * speed, name + ": no series force builds up");
    ExpectWheelLoads(assembled, *scene.initial_context, start, name);
    return velocities.dot(forces) / velocities.dot(momenta);
}

// Puts the bodies out of place by turns, to either side.
cfg::MechanicalAssemblyInput Disordered(cfg::MechanicalAssemblyInput input) {
    double sign = 1.0;
    for (auto& placed : input.blocks.front().free_bodies) {
        auto& body = std::get<cfg::FreeBodyStartupState>(placed);
        sign = -sign;
        body.lateral_offset_in_local_track_frame_meters += 3e-3 * sign;
        body.vertical_offset_in_local_track_frame_meters += -5e-3 + 5e-3 * sign;
        body.rotation_local_track_from_body =
            Eigen::AngleAxisd(2e-3 * sign, Vector3d(1.0, 2.0, -1.5).normalized()) *
            body.rotation_local_track_from_body;
    }
    return input;
}

// The stored states shift the rails by an offset, for GZ18 by -3.0557e-4 m along z,
// which points down. The solver shifts the vehicle instead. The stored wheel speeds
// of IRW agree with its own to 7e-8.
void CheckAgainstStoredStates(const std::filesystem::path& root) {
    for (const auto& [vehicle, rounding] : {std::pair{"gz18", 1e-11}, std::pair{"irw", 1e-5}}) {
        const std::string name(vehicle);
        const auto stored = LibraryVehicle(root, vehicle);
        const auto start = SolveRunningStart(stored, kSpeed);
        ExpectNear(ExpectFreeRun(start, name), 0.0, 1e-8, name + " runs on undisturbed");
        const double offset = stored.contact->rail_profile_reference_vertical_offset_meters;
        for (const auto& placed : stored.blocks.front().free_bodies) {
            const auto& expected = std::get<cfg::FreeBodyStartupState>(placed);
            const auto& found = OnTrack(start, expected.body_name);
            const std::string body = name + ": " + expected.body_name;
            ExpectNear(Height(found), Height(expected) - offset, 1e-11, body + " in height");
            ExpectNear(Across(found), Across(expected), 1e-10, body + " across the track");
            ExpectNear((Velocity(found) - Velocity(expected)).norm(), 0.0, 1e-9,
                       body + " in speed");
            ExpectNear((Turning(found) - Turning(expected)).norm(), 0.0, rounding,
                       body + " in turning");
        }
        const auto& joints = stored.blocks.front().revolute_joints;
        for (std::size_t i = 0; i < joints.size(); ++i)
            ExpectNear(start.blocks.front().revolute_joints[i].angular_rate_radians_per_second,
                       joints[i].angular_rate_radians_per_second, rounding,
                       name + ": the rate of " + joints[i].joint_name);
    }
}

// 12 t more in the car body press its four air springs of 230 kN/m. Height points down.
void CheckLoad(const std::filesystem::path& root) {
    const auto air_springs = [](const cfg::MechanicalAssemblyInput& start) {
        return Height(OnTrack(start, "carbody")) - Height(OnTrack(start, "front_bogie_frame"));
    };
    const auto empty = StandingDraft(root, "gz18");
    auto loaded = empty;
    AddLoad(loaded, "carbody", 12000.0, 0.0);
    ExpectNear(air_springs(SolveRunningStart(loaded, kSpeed)) -
                   air_springs(SolveRunningStart(empty, kSpeed)),
               12000.0 * kGravity / (4.0 * 230e3), 1e-9, "gz18: the air springs give way");
}

// 0.2 s are more than a turn of the wheels. The vehicle may not stir in them, and
// what the wheels' angle could excite would show.
void ExpectSteadyRun(const cfg::MechanicalAssemblyInput& start) {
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
    ExpectNear(moved.x(), 0.2 * kSpeed, 1e-6, "the loaded gz18 runs on");
    for (std::size_t i = 0; i < before.size(); ++i) {
        const auto& name =
            std::get<cfg::FreeBodyStartupState>(start.blocks.front().free_bodies[i]).body_name;
        ExpectNear((after[i].translation() - before[i].translation() - moved).norm(), 0.0, 1e-8,
                   "the loaded gz18 keeps its shape at " + name);
        ExpectNear((after[i].rotation().col(1) - before[i].rotation().col(1)).norm(), 0.0, 1e-8,
                   "the loaded gz18 keeps its direction at " + name);
    }
    ExpectWheelLoads(assembled, context, start, "gz18 after 0.2 s");
}

// The same start, at another speed: in the same pose, with velocities in proportion.
void ExpectSameStart(const cfg::MechanicalAssemblyInput& other, double speed,
                     const cfg::MechanicalAssemblyInput& start, double tolerance,
                     const std::string& name) {
    (void)ExpectFreeRun(other, name, speed);
    for (const auto& placed : start.blocks.front().free_bodies) {
        const auto& body = std::get<cfg::FreeBodyStartupState>(placed);
        const auto& found = OnTrack(other, body.body_name);
        const std::string where = name + ": " + body.body_name;
        ExpectNear(Across(found), Across(body), tolerance, where + " across the track");
        ExpectNear(Height(found), Height(body), tolerance, where + " in height");
        ExpectNear((Velocity(found) / speed - Velocity(body) / kSpeed).norm(), 0.0, tolerance,
                   where + " in speed");
        ExpectNear((Turning(found) / speed - Turning(body) / kSpeed).norm(), 0.0, tolerance,
                   where + " in turning");
    }
}

void CheckUnevenLoad(const std::filesystem::path& root) {
    auto loaded = StandingDraft(root, "gz18");
    AddLoad(loaded, "carbody", 12000.0, 0.3);
    const auto start = SolveRunningStart(loaded, kSpeed);
    Expect(ExpectFreeRun(start, "loaded gz18") < 0.0, "an uneven load meets a resistance");
    ExpectSteadyRun(start);

    ExpectSameStart(SolveRunningStart(Disordered(loaded), kSpeed), kSpeed, start, 1e-10,
                    "gz18 from a disordered pose");
    // Creep does not depend on the speed. The damping of the contact does, and it
    // shifts wheelsets that run at a small yaw by some 10 nm.
    for (const double speed : {5.0 / 3.6, 300.0 / 3.6})
        ExpectSameStart(SolveRunningStart(loaded, speed), speed, start, 2e-8,
                        "gz18 at " + std::to_string(speed) + " m/s");
}

// A disc welded to a wheelset is part of it, wherever its origin lies and whichever
// of the two the weld names first.
void CheckWeldedToWheel(const std::filesystem::path& root) {
    auto loaded = StandingDraft(root, "gz18");
    AddLoad(loaded, "carbody", 12000.0, 0.3);
    const auto disc = Body("disc", 100.0, {-0.2, 0.0, 0.1}, false);
    auto whole = loaded;
    for (auto& body : whole.blocks.front().mechanics.rigid_bodies)
        if (body.name == "front_leading_wheelset") {
            body.mass_kilograms += disc.mass_kilograms;
            body.inertia_moments_about_center_of_mass_kilogram_square_meters +=
                disc.inertia_moments_about_center_of_mass_kilogram_square_meters;
        }
    const auto expected = SolveRunningStart(whole, kSpeed);
    for (const bool disc_first : {false, true}) {
        auto welded = loaded;
        auto& mechanics = welded.blocks.front().mechanics;
        mechanics.rigid_bodies.push_back(disc);
        mechanics.fixed_frames.push_back({"seat", "front_leading_wheelset", {0.2, 0.0, -0.1}});
        mechanics.weld_joints.push_back(
            {"weld", disc_first ? "disc" : "seat", disc_first ? "seat" : "disc"});
        ExpectSameStart(SolveRunningStart(welded, kSpeed), kSpeed, expected, 1e-10,
                        "gz18 with a disc welded to a wheelset");
    }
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

// A wheelset of which the right wheel turns on the axle by itself. Wheels of one size
// run alike, so that it does not turn against the axle.
void CheckOneIndependentWheel(const std::filesystem::path& root) {
    auto input = StandingDraft(root, "gz18");
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "wheel", 300.0, "front_leading_wheelset", -Vector3d::UnitY());
    for (auto& interface : vehicle.contact->interfaces)
        if (interface.interface_name == "front_leading_wheelset.right") {
            interface.wheel_body_name = "wheel";
            interface.independent_wheel_revolute_joint_name = "wheel_bearing";
        }
    const auto start = SolveRunningStart(input, kSpeed);
    (void)ExpectFreeRun(start, "gz18 with one independent wheel");
    ExpectNear(start.blocks.front().revolute_joints.back().angular_rate_radians_per_second, 0.0,
               1e-8, "the independent wheel turns like the axle");
}

// What a wheelset carries by a joint that cannot undo its turning turns along: the cross
// of a universal joint, and the shaft behind it.
void CheckCarriedByWheel(const std::filesystem::path& root) {
    auto input = StandingDraft(root, "gz18");
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "cross", 20.0, "front_leading_wheelset", Vector3d::UnitX());
    AddInBearing(vehicle, "shaft", 20.0, "cross", Vector3d::UnitZ());
    const auto start = SolveRunningStart(input, kSpeed);
    (void)ExpectFreeRun(start, "gz18 with a universal joint");
    const auto& rates = start.blocks.front().revolute_joints;
    for (std::size_t i = rates.size() - 2; i < rates.size(); ++i)
        ExpectNear(rates[i].angular_rate_radians_per_second, 0.0, 1e-9,
                   "the universal joint turns along: " + rates[i].joint_name);
}

// A bearing drawn askew on the axle, which a spring puts straight. The box in it keeps from
// turning in the pose found, not in the one drawn.
void CheckBearingPutStraight(const std::filesystem::path& root) {
    auto input = StandingDraft(root, "gz18");
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "seat", 20.0, "front_leading_wheelset", Vector3d::UnitX(), 0.1);
    AddInBearing(vehicle, "box", 20.0, "seat", Vector3d::UnitY());
    vehicle.mechanics.fixed_frames.push_back({"stop", "front_leading_wheelset", {0.0, 0.3, 0.0}});
    vehicle.mechanics.fixed_frames.push_back({"lug", "seat", {0.0, 0.3, 0.0}});
    vehicle.mechanics.translational_spring_dampers.push_back(
        VerticalSpring("spring", "lug", "stop"));
    vehicle.translational_spring_dampers.push_back({"spring", Vector3d::Zero()});
    const auto start = SolveRunningStart(input, kSpeed);
    (void)ExpectFreeRun(start, "gz18 with a bearing put straight");
    ExpectNear(Turning(OnTrack(start, "front_leading_wheelset")).y() +
                   start.blocks.front().revolute_joints.back().angular_rate_radians_per_second,
               0.0, 1e-9, "the box keeps from turning");
}

// Neither the speed of the vehicle nor its change on a grade reaches what neither runs
// on the track nor rolls on it: a rotor in the bogie, a ring that a wheelset turns in,
// and a stone on the ground.
void CheckOtherMotions(const std::filesystem::path& root) {
    constexpr double turning = 30.0;
    auto input = StandingDraft(root, "gz18");
    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, -0.005}}, {}};
    auto& vehicle = input.blocks.front();
    AddInBearing(vehicle, "rotor", 50.0, "front_bogie_frame", Vector3d::UnitY(), 0.0, turning);
    AddInBearing(vehicle, "ring", 50.0, "front_leading_wheelset", Vector3d::UnitY(), 0.0, turning);
    auto& ground = AddInstance(input, "ground");
    ground.mechanics.rigid_bodies.push_back(Body("ground/stone", 50.0, Vector3d::Zero()));
    ground.free_bodies.push_back(AtWorld("ground/stone", {0.0, 3.0, 0.0}));
    ground.mechanics.fixed_frames.push_back({"ground/foot", "world", {0.0, 3.0, 0.0}});
    ground.mechanics.translational_spring_dampers.push_back(
        VerticalSpring("ground/spring", "ground/stone", "ground/foot"));
    ground.translational_spring_dampers.push_back(
        {"ground/spring", {0.0, 0.0, -50.0 * kGravity}});

    // The second speed is set in the state that the first one gave.
    auto start = input;
    for (const double speed : {kSpeed, 2.0 * kSpeed}) {
        start = SolveRunningStart(start, speed);
        const auto& rates = start.blocks.front().revolute_joints;
        ExpectNear(rates[rates.size() - 2].angular_rate_radians_per_second, turning, 1e-12,
                   "the rotor goes on as stated");
        ExpectNear(Turning(OnTrack(start, "front_leading_wheelset")).y() +
                       rates.back().angular_rate_radians_per_second,
                   turning, 1e-9, "the ring goes on as stated");
        ExpectNear(std::get<cfg::WorldBodyInitialState>(start.blocks.back().free_bodies.front())
                       .origin_velocity_in_world_meters_per_second.norm(),
                   0.0, 1e-12, "the stone stays where it is");

        const auto scene = cfg::AssembleMechanicalSystem(start);
        const auto& assembled = *scene.vehicle_system;
        const auto& model = assembled.model();
        Eigen::VectorXd derivatives(assembled.system().continuous_state_size());
        assembled.compiled_plan().CalcStateTimeDerivatives(*scene.initial_context, derivatives);
        const auto accelerations = derivatives.segment(model.num_generalized_positions(),
                                                       model.num_generalized_velocities());
        const auto of_joint = [&](const char* name) {
            return accelerations[model.GetJointVelocityRange(model.GetJointByName(name)).start()];
        };
        const auto of_body = [&](const std::string& name) {  // turning, then running
            return accelerations.segment<6>(
                model.GetFreeBodyVelocityRange(model.GetRigidBodyByName(name)).start());
        };
        const double forwards = of_body("carbody")[3];
        Expect(forwards > 0.02, "gz18 gathers speed");
        for (const auto& placed : start.blocks.front().free_bodies) {
            const auto& name = std::get<cfg::FreeBodyStartupState>(placed).body_name;
            ExpectNear(of_body(name)[3], forwards, 1e-5, "gz18 gathers speed as a whole: " + name);
        }
        ExpectNear(of_joint("rotor_bearing"), 0.0, 1e-3, "the rotor gathers none");
        ExpectNear(of_body("front_leading_wheelset")[1] + of_joint("ring_bearing"), 0.0, 1e-3,
                   "the ring gathers none");
    }
}

// Without friction in its bearings the vehicle rolls down like a body whose mass
// includes the turning of its wheels. Their rolling radius is that of the stored
// state. The creep that drives the wheels adds some 1e-5 of the acceleration.
void CheckGrade(const std::filesystem::path& root) {
    constexpr double grade = -0.005;
    auto input = StandingDraft(root, "gz18");
    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, grade}}, {}};
    const double change = ExpectFreeRun(SolveRunningStart(input, kSpeed), "gz18 on a grade");
    const auto stored = LibraryVehicle(root, "gz18");
    double mass = 0.0, turning = 0.0;
    for (const auto& body : input.blocks.front().mechanics.rigid_bodies) {
        mass += body.mass_kilograms;
        if (body.name.ends_with("wheelset"))
            turning += body.inertia_moments_about_center_of_mass_kilogram_square_meters.y() *
                       (Turning(OnTrack(stored, body.name)) / kSpeed).squaredNorm();
    }
    const double expected =
        -kGravity * grade / std::hypot(1.0, grade) * mass / (mass + turning);
    ExpectNear(change * kSpeed, expected, 2e-5 * expected, "gz18 rolls down a grade");

    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, -grade}}, {}};
    input.track->geometry.superelevation_profile = {{cfg::ConstantScalarSegment{2000.0, 0.05}}, {}};
    Expect(ExpectFreeRun(SolveRunningStart(input, kSpeed), "gz18 uphill on canted track") < 0.0,
           "gz18 slows down uphill");
}

void CheckConsist(const std::filesystem::path& root) {
    const auto consist = orvd::vehicle_project::ReadProjectDocument(
        root / "vehicle_library/gz18/consists/three_car.json", {});
    auto single = LibraryVehicle(root, "gz18");
    auto input = orvd::vehicle_project::ResolveProjectAssemblyInput(
        consist.model, kGravity, std::move(single.track), std::move(single.contact));
    AddLoad(input, "car_2/carbody", 12000.0, 0.3);
    (void)ExpectFreeRun(SolveRunningStart(input, kSpeed), "consist");
}

// Wheels that turn independently do not centre themselves. From another pose the
// vehicle settles in another state, which is as good a start.
void CheckIndependentWheels(const std::filesystem::path& root) {
    const auto draft = StandingDraft(root, "irw");
    const auto other = SolveRunningStart(Disordered(draft), kSpeed);
    (void)ExpectFreeRun(other, "irw beside the centre");

    // A little more load on one side sends them to the flange. On the way there a
    // contact patch splits in two, which makes the contact force jump.
    auto loaded = draft;
    AddLoad(loaded, "carbody", 5000.0, 0.09);
    (void)ExpectFreeRun(SolveRunningStart(loaded, kSpeed), "irw at the flange");
}

// A wheelset pulls a series spring-damper away from a post beside the track or pushes it
// towards one. The force is that of the damper at this speed, 10 N s/m up to a knee at 100 N
// and 3 N s/m beyond it. A wheelset that settles by 0.2 mm inclines the line to the post a
// little.
void CheckWorkedSeriesElements(const std::filesystem::path& root) {
    constexpr double damping = 10.0, knee = 100.0, beyond = 3.0, stiffness = 1e6;
    const auto wheelset_and_post = [&](double ahead) {
        auto input = Wheelset(root, 1500.0, 0.0, 0.42);
        input.blocks.front().mechanics.fixed_frames.push_back(
            {"post", "world", {5.0 + ahead, 0.0, -0.42}});
        return input;
    };
    auto along = wheelset_and_post(0.0);
    along.blocks.front().mechanics.series_spring_viscous_dampers.push_back(
        {"drag", "post", "axle", "longitudinal", stiffness, damping});
    const auto start = SolveRunningStart(along, kSpeed);
    Expect(ExpectFreeRun(start, "a dragged wheelset") < 0.0, "the drag slows the wheelset down");
    ExpectNear(start.blocks.front()
                   .series_spring_viscous_dampers.front()
                   .reference_end_axial_force_newtons,
               damping * kSpeed, 1e-9, "the force of a series spring-damper");
    for (const double ahead : {-10.0, 10.0})
        for (const double speed : {0.5 * knee / damping, kSpeed}) {
            auto between = wheelset_and_post(ahead);
            auto& mechanics = between.blocks.front().mechanics;
            mechanics.point_to_point_series_spring_bilinear_dampers.push_back(
                {"drag", "post", "axle", stiffness, damping, knee, beyond});
            const auto found = SolveRunningStart(between, speed);
            (void)ExpectFreeRun(found, "a wheelset and a post", speed);
            const double pull =
                speed < knee / damping ? damping * speed : knee + beyond * (speed - knee / damping);
            ExpectNear(found.blocks.front()
                           .point_to_point_series_spring_bilinear_dampers.front()
                           .reference_end_axial_force_newtons,
                       std::copysign(pull, -ahead), 1e-6, "the force of a bilinear series damper");
        }
}

void CheckRefusals(const std::filesystem::path& root) {
    const auto refusal = [](const cfg::MechanicalAssemblyInput& vehicle, double speed = kSpeed) {
        return RefusalOf<std::exception>([&] { (void)SolveRunningStart(vehicle, speed); });
    };
    const auto gz18 = StandingDraft(root, "gz18");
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
    auto beside = gz18;
    for (auto& body : beside.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(body).lateral_offset_in_local_track_frame_meters += 1.0;
    Expect(!RefusalOf<orvd::equilibrium::SolutionNotFound>(
                [&] { (void)SolveRunningStart(beside, kSpeed); })
                .empty(),
           "a vehicle beside its track finds no start");
    const auto block = BlockOnSprings(400.0, Vector3d::Zero(), {Vector3d::Zero()});
    Expect(refusal(block).contains("wheels on rails"), "a body without wheels is refused");
    const auto vtt =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    Expect(refusal(orvd::vehicle_project::ResolveProjectAssemblyInput(vtt.model, kGravity, {}, {}))
               .contains("tyre"),
           "a road vehicle is refused");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_running_start DATA_ROOT\n");
        return 2;
    }
    CheckAgainstStoredStates(argv[1]);
    CheckLoad(argv[1]);
    CheckUnevenLoad(argv[1]);
    CheckWeldedToWheel(argv[1]);
    CheckOneIndependentWheel(argv[1]);
    CheckCarriedByWheel(argv[1]);
    CheckBearingPutStraight(argv[1]);
    CheckOtherMotions(argv[1]);
    CheckGrade(argv[1]);
    CheckConsist(argv[1]);
    CheckIndependentWheels(argv[1]);
    CheckWorkedSeriesElements(argv[1]);
    CheckRefusals(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS running start\n");
    return 0;
}
