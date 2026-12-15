// How a rail vehicle starts to run freely: GZ18 and IRW against the start-up
// states of their SIMPACK models, an unevenly loaded GZ18 that is then integrated,
// a consist, and a grade to roll down.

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
#include "orvd/equilibrium/solve_static_equilibrium.h"
#include "orvd/equilibrium/solve_straight_running_start.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::SolveStaticEquilibrium;
using orvd::equilibrium::SolveStraightRunningStart;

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
        const auto start = SolveStraightRunningStart(stored, kSpeed);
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
    // For IRW, SIMPACK keeps the pose of rest and offsets the rail by +2.4683e-9 m.
    const auto irw = StandingDraft(root, "irw");
    ExpectNear(Height(OnTrack(SolveStaticEquilibrium(irw), "carbody")) -
                   Height(OnTrack(SolveStraightRunningStart(irw, kSpeed), "carbody")),
               2.4683e-9, 1e-11, "irw runs higher than it stands");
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

void CheckUnevenLoad(const std::filesystem::path& root) {
    auto loaded = StandingDraft(root, "gz18");
    AddLoad(loaded, "carbody", 12000.0, 0.3);
    const auto start = SolveStraightRunningStart(loaded, kSpeed);
    Expect(ExpectFreeRun(start, "loaded gz18") < 0.0, "an uneven load meets a resistance");
    ExpectSteadyRun(start);

    const auto expect_the_same = [&](const cfg::MechanicalAssemblyInput& other, double speed,
                                     double tolerance, const std::string& name) {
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
    };
    expect_the_same(SolveStraightRunningStart(Disordered(loaded), kSpeed), kSpeed, 1e-10,
                    "gz18 from a disordered pose");
    // Creep does not depend on the speed. The damping of the contact does, and it
    // shifts wheelsets that run at a small yaw by some 10 nm.
    for (const double speed : {5.0 / 3.6, 300.0 / 3.6})
        expect_the_same(SolveStraightRunningStart(loaded, speed), speed, 2e-8,
                        "gz18 at " + std::to_string(speed) + " m/s");
}

// Without friction in its bearings the vehicle rolls down like a body whose mass
// includes the turning of its wheels. Their rolling radius is that of the stored
// state. The creep that drives the wheels adds some 1e-5 of the acceleration.
void CheckGrade(const std::filesystem::path& root) {
    constexpr double grade = -0.005;
    auto input = StandingDraft(root, "gz18");
    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, grade}}, {}};
    const double change =
        ExpectFreeRun(SolveStraightRunningStart(input, kSpeed), "gz18 on a grade");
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
    Expect(ExpectFreeRun(SolveStraightRunningStart(input, kSpeed), "gz18 uphill on canted track") <
               0.0,
           "gz18 slows down uphill");
}

void CheckConsist(const std::filesystem::path& root) {
    const auto consist = orvd::vehicle_project::ReadProjectDocument(
        root / "vehicle_library/gz18/consists/three_car.json", {});
    auto single = LibraryVehicle(root, "gz18");
    auto input = orvd::vehicle_project::ResolveProjectAssemblyInput(
        consist.model, kGravity, std::move(single.track), std::move(single.contact));
    AddLoad(input, "car_2/carbody", 12000.0, 0.3);
    (void)ExpectFreeRun(SolveStraightRunningStart(input, kSpeed), "consist");
}

// Wheels that turn independently do not centre themselves. From another pose the
// vehicle settles in another state, which is as good a start.
void CheckIndependentWheels(const std::filesystem::path& root) {
    const auto draft = StandingDraft(root, "irw");
    const auto other = SolveStraightRunningStart(Disordered(draft), kSpeed);
    (void)ExpectFreeRun(other, "irw beside the centre");

    // A little more load on one side sends them to the flange. On the way there a
    // contact patch splits in two, which makes the contact force jump.
    auto loaded = draft;
    AddLoad(loaded, "carbody", 5000.0, 0.09);
    (void)ExpectFreeRun(SolveStraightRunningStart(loaded, kSpeed), "irw at the flange");
}

void CheckRefusals(const std::filesystem::path& root) {
    const auto refusal = [](const cfg::MechanicalAssemblyInput& vehicle, double speed = kSpeed) {
        return RefusalOf<std::exception>(
            [&] { (void)SolveStraightRunningStart(vehicle, speed); });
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
    auto block = BlockOnSprings(400.0, Vector3d::Zero(), {Vector3d::Zero()});
    block.blocks.front().translational_spring_dampers.push_back({"spring0", Vector3d::Zero()});
    Expect(refusal(block).contains("wheels on rails"), "a body without wheels is refused");
    const auto vtt =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    Expect(refusal(orvd::vehicle_project::ResolveProjectAssemblyInput(vtt.model, kGravity, {}, {}))
               .contains("tyre"),
           "a road vehicle is refused");

    auto blocked = Wheelset(root, 1500.0, 0.0, 0.42);
    blocked.blocks.front().mechanics.rigid_bodies.push_back(
        Body("box", 50.0, Vector3d::Zero(), false));
    blocked.blocks.front().mechanics.weld_joints.push_back({"weld", "axle", "box"});
    Expect(refusal(blocked).contains("wheel 'axle' cannot turn"),
           "a wheel welded to another body is refused by name");
    auto dragged = Wheelset(root, 1500.0, 0.0, 0.42);
    dragged.blocks.front().mechanics.fixed_frames.push_back({"post", "world", {5.0, 0.0, -0.42}});
    dragged.blocks.front().mechanics.series_spring_viscous_dampers.push_back(
        {"drag", "post", "axle", "longitudinal", 1e6, 1e4});
    Expect(refusal(dragged).contains("'drag'"),
           "a series element that the run keeps stretching is refused by name");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_straight_running_start DATA_ROOT\n");
        return 2;
    }
    CheckAgainstStoredStates(argv[1]);
    CheckUnevenLoad(argv[1]);
    CheckGrade(argv[1]);
    CheckConsist(argv[1]);
    CheckIndependentWheels(argv[1]);
    CheckRefusals(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS straight running start\n");
    return 0;
}
