// How a vehicle on tyres starts to run freely: VTT against the static equilibria that SIMPACK
// finds for it at 6 m/s, uneven loads and resistances that make it drift and turn, what its
// speed leaves alone, and the ways in which tyres can share an axle.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::SolveRunningStart;

constexpr double kSpeed = 6.0;
const Vector3d kDown = Vector3d::UnitZ();

const cfg::WorldBodyInitialState& FirstBody(const cfg::MechanicalAssemblyInput& input) {
    return std::get<cfg::WorldBodyInitialState>(input.blocks.front().free_bodies.front());
}
cfg::WorldBodyInitialState& FirstBody(cfg::MechanicalAssemblyInput& input) {
    return std::get<cfg::WorldBodyInitialState>(input.blocks.front().free_bodies.front());
}

// The library's VTT in its pose for 6 m/s, at rest.
cfg::MechanicalAssemblyInput RoadVehicle(const std::filesystem::path& root) {
    const auto vtt =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    auto input = orvd::vehicle_project::ResolveProjectAssemblyInput(vtt.model, kGravity, {}, {});
    FirstBody(input).origin_velocity_in_world_meters_per_second.setZero();
    for (auto& joint : input.blocks.front().revolute_joints)
        joint.angular_rate_radians_per_second = 0.0;
    return input;
}

void SetRollingResistance(cfg::MechanicalAssemblyInput& input, double coefficient) {
    for (auto& tyre : input.blocks.front().mechanics.tyre_road_contacts)
        tyre.parameters.rolling_resistance_coefficient = coefficient;
}

// Car 1 with 3 t to the right, on tyres that resist.
cfg::MechanicalAssemblyInput UnevenlyLoaded(const std::filesystem::path& root) {
    auto input = RoadVehicle(root);
    AddLoad(input, "car1", 3000.0, 0.5);
    SetRollingResistance(input, 0.01);
    return input;
}

void AddBodyInBearing(cfg::MechanicalAssemblyBlock& vehicle, const std::string& name, double mass,
                      const std::string& carrier, const Vector3d& axis, double rate = 0.0) {
    vehicle.mechanics.rigid_bodies.push_back(Body(name, mass, Vector3d::Zero(), false));
    vehicle.mechanics.revolute_joints.push_back({name + "_bearing", carrier, name, axis});
    vehicle.revolute_joints.push_back({name + "_bearing", 0.0, rate});
}

// Starts the vehicle as the solver returned it. All its speeds may change in one proportion,
// and the velocities of its free bodies turn with it. Nothing else may move any part, and no
// tyre force may change. Returns the proportion in 1/s.
double ExpectFreeRun(const cfg::MechanicalAssemblyInput& start, const std::string& name,
                     double speed = kSpeed) {
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& model = assembled.model();
    const auto& system = assembled.system();
    const int nq = model.num_generalized_positions(), nv = model.num_generalized_velocities();
    Eigen::VectorXd state(system.continuous_state_size()), rates(state.size());
    system.CopyContinuousState(*scene.initial_context, state);
    assembled.compiled_plan().CalcStateTimeDerivatives(*scene.initial_context, rates);
    const Eigen::VectorXd velocities = state.segment(nq, nv);

    const auto& first = FirstBody(start);
    const Vector3d velocity = first.origin_velocity_in_world_meters_per_second;
    const Vector3d ahead = first.world_pose.rotation_reference_from_body * Vector3d::UnitX();
    ExpectNear(velocity.dot(Vector3d(ahead.x(), ahead.y(), 0.0).normalized()), speed, 1e-8,
               name + " goes forward at the stated speed");
    const Vector3d turning =
        velocities.segment<3>(0).dot(kDown) * kDown;  // of the first body, which does not roll
    const double proportion =
        (Vector3d(rates.segment<3>(nq + 3)) - turning.cross(velocity)).dot(velocity) /
        velocity.squaredNorm();
    Eigen::VectorXd excess = rates.segment(nq, nv) - proportion * velocities;
    for (const auto& block : model.coordinate_blocks())
        if (std::holds_alternative<orvd::multibody_model::RigidBodyHandle>(block.owner))
            excess.segment<3>(block.velocities.start()) -=
                turning.cross(Vector3d(velocities.segment<3>(block.velocities.start())));
    Eigen::MatrixXd mass(nv, nv);
    model.CalcGeneralizedMassMatrix(
        system.GetMultibodyComponentView(*scene.initial_context, system.multibody_component())
            .context(),
        mass);
    const double tolerance = 1e-8 * Weight(start);
    ExpectNear((mass * excess).lpNorm<Eigen::Infinity>(), 0.0, tolerance,
               name + ": all speeds change in one proportion");
    ExpectNear(rates.tail(state.size() - nq - nv).lpNorm<Eigen::Infinity>(), 0.0, tolerance * speed,
               name + ": no tyre force builds up");
    return proportion;
}

// The same start wherever the vehicle heads.
void ExpectSameStart(const cfg::MechanicalAssemblyInput& found,
                     const cfg::MechanicalAssemblyInput& expected, const std::string& name) {
    const auto in_body = [](const cfg::WorldBodyInitialState& body, const Vector3d& in_world) {
        return Vector3d(body.world_pose.rotation_reference_from_body.conjugate() * in_world);
    };
    const auto& a = FirstBody(found);
    const auto& b = FirstBody(expected);
    ExpectNear(a.world_pose.position_meters.z(), b.world_pose.position_meters.z(), 1e-10,
               name + " in height");
    ExpectNear((in_body(a, kDown) - in_body(b, kDown)).norm(), 0.0, 1e-10, name + " in leaning");
    ExpectNear((in_body(a, a.origin_velocity_in_world_meters_per_second) -
                in_body(b, b.origin_velocity_in_world_meters_per_second))
                   .norm(),
               0.0, 1e-9, name + " in velocity");
    ExpectNear((a.angular_velocity_in_body_radians_per_second -
                b.angular_velocity_in_body_radians_per_second)
                   .norm(),
               0.0, 1e-9, name + " in turning");
    const auto& joints = found.blocks.front();
    const auto& stated = expected.blocks.front();
    for (std::size_t i = 0; i < stated.prismatic_joints.size(); ++i)
        ExpectNear(joints.prismatic_joints[i].displacement_meters,
                   stated.prismatic_joints[i].displacement_meters, 1e-10,
                   name + " in " + stated.prismatic_joints[i].joint_name);
    for (std::size_t i = 0; i < stated.ball_rpy_joints.size(); ++i)
        ExpectNear((joints.ball_rpy_joints[i].roll_pitch_yaw_angles_radians -
                    stated.ball_rpy_joints[i].roll_pitch_yaw_angles_radians)
                       .norm(),
                   0.0, 1e-10, name + " in " + stated.ball_rpy_joints[i].joint_name);
    for (std::size_t i = 0; i < stated.revolute_joints.size(); ++i)
        ExpectNear(joints.revolute_joints[i].angular_rate_radians_per_second,
                   stated.revolute_joints[i].angular_rate_radians_per_second, 1e-8,
                   name + " in the rate of " + stated.revolute_joints[i].joint_name);
    for (std::size_t i = 0; i < stated.tyre_lateral_forces.size(); ++i)
        ExpectNear(joints.tyre_lateral_forces[i].lateral_force_newtons,
                   stated.tyre_lateral_forces[i].lateral_force_newtons, 1e-3,
                   name + " in the side force of " + stated.tyre_lateral_forces[i].tyre_name);
}

// SIMPACK's static equilibrium with the speed held, to 1e-9. Its axes point to the left and up.
struct SimpackEquilibrium {
    double load_kilograms;      // in car 1
    double load_ahead_meters;   // of its mass centre
    std::array<double, 3> heights_meters;
    std::array<double, 3> pitch_angles_radians;
    std::array<double, 6> travels_meters;  // of the front and rear wheels of each car
    std::array<double, 6> wheel_speeds_radians_per_second;
};

void CheckAgainstSimpack(const std::filesystem::path& root) {
    for (const SimpackEquilibrium& simpack :
         {SimpackEquilibrium{0.0,
                             0.0,
                             {0.443008515625522, 0.443008515625522, 0.443008515625522},
                             {0.0, 0.0, 0.0},
                             {-0.101837142857143, -0.101837142857143, -0.101837142857143,
                              -0.101837142857143, -0.101837142857143, -0.101837142857143},
                             {13.4477475835608, 13.4477475835608, 13.4477475835608,
                              13.4477475835608, 13.4477475835608, 13.4477475835608}},
          {3000.0,
           0.0,
           {0.426326652175843, 0.439571731505471, 0.443645137309441},
           {0.00141006461759589, 0.00108900763654903, -0.000320440293959227},
           {-0.090364830204869, -0.095309616896980, -0.098073541715195, -0.101892452530366,
            -0.102742461647629, -0.101618747697686},
           {13.7495127852616, 13.6178021346187, 13.5452743885812, 13.4463257593614,
            13.4244974102196, 13.4533685175657}},
          {3000.0,
           1.0,
           {0.424916772206531, 0.441302344654514, 0.443324562862117},
           {0.00255098872062819, 0.000540631515500978, -0.000159080884627559},
           {-0.087603769261574, -0.096549520875353, -0.099968721192768, -0.101864597499690,
            -0.102286583109454, -0.101728721272618},
           {13.8241763197841, 13.5851744463262, 13.4959878672448, 13.4470415454362,
            13.4361950925334, 13.4505374707395}}}) {
        const std::string name = "vtt with " + std::to_string(int(simpack.load_kilograms)) +
                                 " kg, " + std::to_string(int(simpack.load_ahead_meters)) +
                                 " m ahead";
        auto input = RoadVehicle(root);
        for (auto& body : input.blocks.front().mechanics.rigid_bodies)
            if (body.name == "car1") {
                body.mass_kilograms += simpack.load_kilograms;
                body.center_of_mass_in_body_frame_meters.x() +=
                    simpack.load_kilograms * simpack.load_ahead_meters / body.mass_kilograms;
            }
        const auto start = SolveRunningStart(input, kSpeed);
        ExpectNear(ExpectFreeRun(start, name), 0.0, 1e-10, name + " runs on undisturbed");

        const auto scene = cfg::AssembleMechanicalSystem(start);
        const auto& system = scene.vehicle_system->system();
        const auto& model = scene.vehicle_system->model();
        const auto multibody =
            system.GetMultibodyComponentView(*scene.initial_context, system.multibody_component());
        const auto& joints = start.blocks.front();
        for (std::size_t car = 0; car < 3; ++car) {
            const std::string body = "car" + std::to_string(car + 1);
            const auto pose =
                model.CalcPoseInWorld(multibody.context(), model.GetRigidBodyByName(body));
            ExpectNear(-pose.translation().z(), simpack.heights_meters[car], 1e-12,
                       name + ": the height of " + body);
            ExpectNear(std::asin(pose.rotation()(2, 0)), simpack.pitch_angles_radians[car], 1e-12,
                       name + ": the pitch of " + body);
            for (std::size_t wheel = 0; wheel < 4; ++wheel) {
                const std::size_t in_car = 4 * car + wheel, axle = 2 * car + wheel / 2;
                ExpectNear(-joints.prismatic_joints[in_car].displacement_meters,
                           simpack.travels_meters[axle], 1e-12,
                           name + ": " + joints.prismatic_joints[in_car].joint_name);
                ExpectNear(-joints.revolute_joints[in_car].angular_rate_radians_per_second,
                           simpack.wheel_speeds_radians_per_second[axle], 1e-11,
                           name + ": " + joints.revolute_joints[in_car].joint_name);
            }
        }
    }
}

// 0.5 s are more than a turn of the wheels. Seen from the first body, nothing may move in them
// but the wheels about their axles. While a vehicle slows down, a turn presses its springs less.
void ExpectSteadyRun(const cfg::MechanicalAssemblyInput& start, const std::string& name,
                     double tolerance) {
    const auto scene = cfg::AssembleMechanicalSystem(start);
    const auto& assembled = *scene.vehicle_system;
    const auto& system = assembled.system();
    const auto& model = assembled.model();
    auto& context = *scene.initial_context;
    const auto& bodies = start.blocks.front().mechanics.rigid_bodies;
    const auto shape = [&] {
        const auto multibody =
            system.GetMultibodyComponentView(context, system.multibody_component());
        const auto pose_of = [&](const std::string& body) {
            return model.CalcPoseInWorld(multibody.context(), model.GetRigidBodyByName(body));
        };
        const auto first = pose_of(FirstBody(start).world_pose.body_name);
        Eigen::MatrixXd places_and_axles(6, bodies.size());
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            const auto pose = pose_of(bodies[i].name);
            places_and_axles.col(static_cast<Eigen::Index>(i))
                << first.rotation().transpose() * (pose.translation() - first.translation()),
                first.rotation().transpose() * pose.rotation().col(1);
        }
        return places_and_axles;
    };
    const Eigen::MatrixXd before = shape();
    orvd::integrators::SystemContinuousStateAdvancer(
        system, assembled.compiled_plan(), context,
        orvd::integrators::SystemIntegrationConfiguration{
            orvd::integrators::Radau5Configuration{{
                1e-10, Eigen::VectorXd::Constant(system.continuous_state_size(), 1e-11)}}},
        orvd::integrators::NoCallTimeAppliedForces{})
        .AdvanceTo(0.5);
    ExpectNear((shape() - before).lpNorm<Eigen::Infinity>(), 0.0, tolerance,
               name + " keeps its shape");
}

void CheckUnevenLoad(const std::filesystem::path& root) {
    const auto loaded = UnevenlyLoaded(root);
    const auto start = SolveRunningStart(loaded, kSpeed);
    Expect(ExpectFreeRun(start, "loaded vtt") < 0.0, "rolling resistance slows it down");
    ExpectSteadyRun(start, "loaded vtt", 1e-8);
    const auto& car = FirstBody(start);
    Expect(std::abs(car.origin_velocity_in_world_meters_per_second.y()) > 1e-6 &&
               std::abs(car.angular_velocity_in_body_radians_per_second.z()) > 1e-8,
           "an uneven load makes it drift and turn");

    ExpectSameStart(SolveRunningStart(start, kSpeed), start, "loaded vtt solved again");
    auto otherwise = loaded;
    auto& pose = FirstBody(otherwise).world_pose;
    pose.position_meters.z() -= 0.01;
    pose.rotation_reference_from_body =
        Eigen::AngleAxisd(2e-3, Vector3d(1.0, 1.0, 0.0).normalized());
    otherwise.blocks.front().ball_rpy_joints.front().roll_pitch_yaw_angles_radians = {1e-3, 1e-3,
                                                                                      5e-3};
    ExpectSameStart(SolveRunningStart(otherwise, kSpeed), start, "vtt from a disordered pose");

    // It drifts and turns as its tyres make it, not as it did before.
    auto turning = start;
    auto& first = FirstBody(turning);
    first.origin_velocity_in_world_meters_per_second.y() = 0.5;
    first.angular_velocity_in_body_radians_per_second =
        first.world_pose.rotation_reference_from_body.conjugate() * Vector3d(0.3 * kDown);
    ExpectSameStart(SolveRunningStart(turning, kSpeed), start, "vtt that drifted and turned");

    auto across = loaded;
    FirstBody(across).world_pose.rotation_reference_from_body =
        Eigen::AngleAxisd(2.0, Vector3d::UnitZ());
    ExpectSameStart(SolveRunningStart(across, kSpeed), start, "vtt in another direction");

    for (const double speed : {0.1, 30.0})
        (void)ExpectFreeRun(SolveRunningStart(loaded, speed),
                            "loaded vtt at " + std::to_string(speed) + " m/s", speed);
}

// The speed of the vehicle does not reach what turns in it on its own.
void CheckRotor(const std::filesystem::path& root) {
    constexpr double turning = 30.0;
    auto input = UnevenlyLoaded(root);
    AddBodyInBearing(input.blocks.front(), "rotor", 50.0, "car2", Vector3d::UnitY(), turning);
    const auto start = SolveRunningStart(input, kSpeed);
    ExpectNear(start.blocks.front().revolute_joints.back().angular_rate_radians_per_second, turning,
               1e-12, "the rotor goes on as stated");
}

// A wheel rolls about its axle whichever way its bearing is declared, with what is welded to
// it, and behind a kingpin that its camber and toe also turn it about.
void CheckWheelMountings(const std::filesystem::path& root) {
    const auto loaded = UnevenlyLoaded(root);
    const auto start = SolveRunningStart(loaded, kSpeed);
    auto reversed = loaded;
    for (auto& joint : reversed.blocks.front().mechanics.revolute_joints)
        if (joint.name == "car1_fl_spin")
            std::swap(joint.parent_frame_name, joint.child_frame_name);
    auto found = SolveRunningStart(reversed, kSpeed);
    for (auto& joint : found.blocks.front().revolute_joints)
        if (joint.joint_name == "car1_fl_spin") joint.angular_rate_radians_per_second *= -1.0;
    ExpectSameStart(found, start, "vtt with a bearing declared from the wheel");

    const auto disc = Body("disc", 40.0, Vector3d::Zero(), false);
    for (const std::string wheel : {"car1_fl_wheel", "car2_fl_wheel"}) {
        auto whole = loaded, welded = loaded;
        for (auto& body : whole.blocks.front().mechanics.rigid_bodies)
            if (body.name == wheel) {
                body.mass_kilograms += disc.mass_kilograms;
                body.inertia_moments_about_center_of_mass_kilogram_square_meters +=
                    disc.inertia_moments_about_center_of_mass_kilogram_square_meters;
            }
        welded.blocks.front().mechanics.rigid_bodies.push_back(disc);
        welded.blocks.front().mechanics.weld_joints.push_back({"weld", wheel, "disc"});
        ExpectSameStart(SolveRunningStart(welded, kSpeed), SolveRunningStart(whole, kSpeed),
                        "vtt with a disc welded to " + wheel);
    }

    auto steered = loaded;
    auto& vehicle = steered.blocks.front();
    auto& mechanics = vehicle.mechanics;
    const auto spin = std::ranges::find(mechanics.revolute_joints, "car1_fl_spin",
                                        &cfg::VehicleRevoluteJointDefinition::name);
    const std::string hub = std::exchange(spin->parent_frame_name, "knuckle_hub");
    AddBodyInBearing(vehicle, "knuckle", 10.0, hub, Vector3d::UnitZ());
    mechanics.fixed_frames.push_back(
        {"knuckle_hub", "knuckle", Vector3d::Zero(),
         (Eigen::AngleAxisd(5e-3, Vector3d::UnitZ()) * Eigen::AngleAxisd(0.02, Vector3d::UnitX()))
             .toRotationMatrix()});
    auto seat =
        *std::ranges::find(mechanics.fixed_frames, hub, &cfg::VehicleFixedFrameDefinition::name);
    seat.name = "track_rod_seat";
    seat.position_in_body_frame_meters += seat.rotation_in_body_frame * Vector3d(0.2, 0.0, 0.0);
    mechanics.fixed_frames.push_back(seat);
    mechanics.fixed_frames.push_back({"arm", "knuckle", {0.2, 0.0, 0.0}});
    mechanics.force_elements.translational_spring_dampers.push_back(
        {.name = "track_rod",
         .reference_frame_name = "arm",
         .opposite_frame_name = "track_rod_seat",
         .parameters = {.stiffness_newtons_per_meter = {0.0, 1e7, 0.0}}});
    vehicle.translational_spring_dampers.push_back({"track_rod", Vector3d::Zero()});
    (void)ExpectFreeRun(SolveRunningStart(steered, kSpeed), "vtt with a wheel on a kingpin");
}

// Two wheels that cannot turn against each other have one speed: twin tyres in one bearing,
// and the wheels of a lorry whose axles are free bodies. Its load tilts the axles, and a
// spring mounted too far ahead steers the front one.
void CheckSharedAxles(const std::filesystem::path& root) {
    auto twins = UnevenlyLoaded(root);
    auto& vehicle = twins.blocks.front();
    auto& tyres = vehicle.mechanics.tyre_road_contacts;
    vehicle.mechanics.rigid_bodies.push_back(Body("twin", 40.0, Vector3d::Zero(), false));
    vehicle.mechanics.fixed_frames.push_back({"twin_seat", "car1_fl_wheel", {0.0, -0.3, 0.0}});
    vehicle.mechanics.weld_joints.push_back({"twin_weld", "twin_seat", "twin"});
    auto& outer = *std::ranges::find(tyres, "car1_fl_wheel",
                                     &orvd::forces::TyreRoadContactDefinition::wheel_body_name);
    outer.parameters.vertical_stiffness_newtons_per_meter /= 2.0;
    auto inner = outer;
    inner.name = "twin_tyre";
    inner.wheel_body_name = "twin";
    tyres.push_back(inner);
    vehicle.tyre_lateral_forces.push_back({"twin_tyre", 0.0});
    const auto twin_start = SolveRunningStart(twins, kSpeed);
    (void)ExpectFreeRun(twin_start, "vtt with twin tyres");
    ExpectSameStart(SolveRunningStart(twin_start, kSpeed), twin_start,
                    "vtt with twin tyres solved again");

    auto lorry = EmptyInput();
    auto& block = AddInstance(lorry);
    block.mechanics.rigid_bodies.push_back(Body("frame", 12000.0, {0.0, 0.4, 0.0}));
    block.free_bodies.push_back(AtWorld("frame", {0.0, 0.0, -1.0}));
    for (const auto& [axle, ahead] : {std::pair{std::string("front"), 2.0}, {"rear", -2.0}}) {
        block.mechanics.rigid_bodies.push_back(Body(axle, 400.0, Vector3d::Zero()));
        block.free_bodies.push_back(AtWorld(axle, {ahead, 0.0, -0.45}));
        for (const auto& [side, right] : {std::pair{std::string("_left"), -1.0}, {"_right", 1.0}}) {
            const std::string wheel = axle + side;
            block.mechanics.rigid_bodies.push_back(Body(wheel, 60.0, Vector3d::Zero(), false));
            block.mechanics.fixed_frames.push_back({wheel + "_seat", axle, {0.0, right, 0.0}});
            block.mechanics.weld_joints.push_back({wheel + "_weld", wheel + "_seat", wheel});
            inner.name = wheel + "_tyre";
            inner.wheel_body_name = wheel;
            inner.parameters.vertical_stiffness_newtons_per_meter = 8e5;
            inner.parameters.rolling_resistance_coefficient = 0.0;
            block.mechanics.tyre_road_contacts.push_back(inner);
            block.tyre_lateral_forces.push_back({inner.name, 0.0});
            block.mechanics.fixed_frames.push_back(
                {wheel + "_foot", axle, {0.0, 0.7 * right, 0.0}});
            block.mechanics.fixed_frames.push_back(
                {wheel + "_mount",
                 "frame",
                 {wheel == "front_left" ? ahead + 0.01 : ahead, 0.7 * right, 0.55}});
            block.mechanics.force_elements.translational_spring_dampers.push_back(
                {.name = wheel + "_spring",
                 .reference_frame_name = wheel + "_mount",
                 .opposite_frame_name = wheel + "_foot",
                 .parameters = {.stiffness_newtons_per_meter = {5e6, 5e6, 5e5},
                                .damping_newton_seconds_per_meter = {1e4, 1e4, 1e4}}});
            block.translational_spring_dampers.push_back({wheel + "_spring", {0.0, 0.0, -28e3}});
        }
    }
    const auto start = SolveRunningStart(lorry, kSpeed);
    (void)ExpectFreeRun(start, "a lorry");
    ExpectSteadyRun(start, "a lorry", 1e-5);
    (void)ExpectFreeRun(SolveRunningStart(start, 2.0 * kSpeed), "the lorry at twice the speed",
                        2.0 * kSpeed);
}

// A car loaded to the right. Each upper arm closes against the top of its knuckle.
void CheckDoubleWishbones(const std::filesystem::path& root) {
    constexpr double speed = 10.0;
    auto input = EmptyInput();
    auto& block = AddInstance(input);
    auto& parts = block.mechanics;
    const auto add_body = [&](const std::string& name, double mass, const Vector3d& centre,
                              const Vector3d& inertia, bool free = false) {
        auto& body = parts.rigid_bodies.emplace_back(Body(name, mass, centre, free));
        body.inertia_moments_about_center_of_mass_kilogram_square_meters = inertia;
    };
    const auto bearing = [&](const std::string& name, const std::string& seat,
                             const std::string& part, const Vector3d& axis) {
        parts.revolute_joints.push_back({name, seat, part, axis});
        block.revolute_joints.push_back({name, 0.0, 0.0});
    };
    add_body("car", 1500.0, {0.1, 0.15, -0.2}, {500.0, 2000.0, 2200.0}, true);
    block.free_bodies.push_back(AtWorld("car", {0.0, 0.0, -0.44}));
    auto tyre = RoadVehicle(root).blocks.front().mechanics.tyre_road_contacts.front();
    tyre.parameters.rolling_resistance_coefficient = 0.01;
    tyre.parameters.vertical_stiffness_newtons_per_meter = 2.5e5;
    std::size_t order = 0;
    for (const auto& [end, x] : {std::pair{std::string("front"), 1.3}, {"rear", -1.3}}) {
        for (const auto& [side, s] : {std::pair{std::string("_left"), -1.0}, {"_right", 1.0}}) {
            const std::string at = end + side;
            auto& frames = parts.fixed_frames;
            add_body(at + "_lower", 8.0, {0.0, 0.17 * s, 0.0}, {0.1, 0.05, 0.12});
            add_body(at + "_knuckle", 15.0, {0.0, 0.05 * s, -0.1}, {0.2, 0.2, 0.15});
            add_body(at + "_upper", 5.0, {0.0, 0.13 * s, 0.0}, {0.05, 0.03, 0.06});
            add_body(at + "_wheel", 25.0, Vector3d::Zero(), {0.9, 1.6, 0.9});
            frames.push_back({at + "_lower_pivot", "car", {x, 0.35 * s, 0.10}});
            frames.push_back({at + "_upper_pivot", "car", {x, 0.42 * s, -0.15}});
            frames.push_back({at + "_lower_end", at + "_lower", {0.0, 0.35 * s, 0.0}});
            frames.push_back({at + "_upper_end", at + "_upper", {0.0, 0.26 * s, 0.02}});
            frames.push_back({at + "_top", at + "_knuckle", {0.0, -0.02 * s, -0.23}});
            frames.push_back({at + "_hub", at + "_knuckle", {0.0, 0.10 * s, -0.09}});
            frames.push_back({at + "_mount", "car", {x, 0.70 * s, 0.10}});
            bearing(at + "_lower_joint", at + "_lower_pivot", at + "_lower", Vector3d::UnitX());
            bearing(at + "_knuckle_joint", at + "_lower_end", at + "_knuckle", Vector3d::UnitX());
            bearing(at + "_upper_joint", at + "_upper_pivot", at + "_upper", Vector3d::UnitX());
            bearing(at + "_spin", at + "_hub", at + "_wheel", Vector3d::UnitY());
            parts.frame_pair_constraints.push_back({.name = at + "_ball",
                                                    .first_frame_name = at + "_top",
                                                    .second_frame_name = at + "_upper_end",
                                                    .origins_held_along = {false, true, true},
                                                    .constraint_order = order++});
            parts.force_elements.translational_spring_dampers.push_back(
                {.name = at + "_spring",
                 .reference_frame_name = at + "_mount",
                 .opposite_frame_name = at + "_lower_end",
                 .parameters = {.stiffness_newtons_per_meter = {0.0, 0.0, 3e4},
                                .damping_newton_seconds_per_meter = {0.0, 0.0, 3e3}}});
            block.translational_spring_dampers.push_back({at + "_spring", {0.0, 0.0, -4000.0}});
            tyre.name = at + "_tyre";
            tyre.wheel_body_name = at + "_wheel";
            parts.tyre_road_contacts.push_back(tyre);
            block.tyre_lateral_forces.push_back({tyre.name, 0.0});
        }
    }
    const auto start = SolveRunningStart(input, speed);
    Expect(ExpectFreeRun(start, "double wishbones", speed) < 0.0, "the tyres slow the car");
    ExpectSteadyRun(start, "double wishbones", 1e-5);

    // The rear wheels drive a pinion through an open differential and a gear.
    // Two springs transmit its motion to the rotor.
    parts.fixed_frames.push_back({"drive", "car", {-1.3, 0.0, 0.05}});
    add_body("cage", 12.0, Vector3d::Zero(), {0.05, 0.08, 0.05});
    bearing("cage_bearing", "drive", "cage", Vector3d::UnitY());
    for (const std::string part : {"pinion", "rotor"}) {
        add_body(part, 6.0, Vector3d::Zero(), {0.01, 0.02, 0.01});
        bearing(part + "_bearing", "drive", part, Vector3d::UnitY());
    }
    for (const double z : {-0.08, 0.08}) {
        const std::string end = z < 0 ? "_top" : "_bottom";
        parts.fixed_frames.push_back({"pinion" + end, "pinion", {0.0, 0.0, z}});
        parts.fixed_frames.push_back({"rotor" + end, "rotor", {0.0, 0.0, z}});
        parts.force_elements.translational_spring_dampers.push_back(
            {.name = "rubber" + end,
             .reference_frame_name = "pinion" + end,
             .opposite_frame_name = "rotor" + end,
             .parameters = {.stiffness_newtons_per_meter = {2e5, 0.0, 2e5},
                            .damping_newton_seconds_per_meter = {20.0, 0.0, 20.0}}});
        block.translational_spring_dampers.push_back({"rubber" + end, Vector3d::Zero()});
    }
    parts.coordinate_couplings.push_back(
        {.name = "differential",
         .terms = {{"cage_bearing", 2.0}, {"rear_left_spin", -1.0}, {"rear_right_spin", -1.0}},
         .constraint_order = order++});
    parts.coordinate_couplings.push_back(
        {.name = "gear",
         .terms = {{"pinion_bearing", 1.0}, {"cage_bearing", 10.0}},
         .constraint_order = order});
    const auto rolling = SolveRunningStart(input, speed);
    const auto again = SolveRunningStart(rolling, speed);
    const auto rate = [&](const std::string& joint) {
        const auto& joints = again.blocks.front().revolute_joints;
        return std::ranges::find(joints, joint, &cfg::RevoluteJointStartupState::joint_name)
            ->angular_rate_radians_per_second;
    };
    const double left = rate("rear_left_spin"), right = rate("rear_right_spin");
    Expect(std::abs(left - right) > 1e-3, "the uneven load gives unequal wheel speeds");
    ExpectNear(rate("cage_bearing"), (left + right) / 2.0, 1e-10, "the cage takes the mean");
    ExpectNear(rate("pinion_bearing"), -10.0 * rate("cage_bearing"), 1e-9, "the gear ratio");
    ExpectNear(rate("rotor_bearing"), rate("pinion_bearing"), 1e-9, "the springs carry the rotor");
    (void)ExpectFreeRun(again, "open differential solved again", speed);
}

void CheckRefusal(const std::filesystem::path& root) {
    auto above = RoadVehicle(root);
    FirstBody(above).world_pose.position_meters.z() -= 0.06;
    Expect(RefusalOf<std::invalid_argument>([&] {
               (void)SolveRunningStart(above, kSpeed);
           }).contains("'car1_fl_tyre'"),
           "a tyre above the road is refused by name");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_running_start_on_road DATA_ROOT\n");
        return 2;
    }
    CheckAgainstSimpack(argv[1]);
    CheckUnevenLoad(argv[1]);
    CheckRotor(argv[1]);
    CheckWheelMountings(argv[1]);
    CheckSharedAxles(argv[1]);
    CheckDoubleWishbones(argv[1]);
    CheckRefusal(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS running start on a road\n");
    return 0;
}
