// The fixed-geometry preload: closed-form statics of small systems, and the GZ18
// and IRW vehicles from drafts that state poses and no preload.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/equilibrium/solution_not_found.h"
#include "orvd/equilibrium/solve_preload.h"
#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::PreloadSolution;
using orvd::equilibrium::RemainingAcceleration;
using orvd::equilibrium::SolutionNotFound;
using orvd::equilibrium::SolvePreload;

// What the input states, or the solution found, for an element.
const cfg::TranslationalSpringDamperNominalForce& NominalForce(
    const cfg::MechanicalAssemblyInput& input, const std::string& element) {
    for (const auto& block : input.blocks)
        for (const auto& record : block.translational_spring_dampers)
            if (record.element_name == element) return record;
    throw std::logic_error("no nominal force for '" + element + "'");
}

// The upward force of a spring on the body at its reference end.
double Lift(const PreloadSolution& solution, const std::string& element) {
    return -NominalForce(solution.input, element)
                .force_on_reference_end_in_reference_frame_newtons.z();
}

const std::vector<cfg::WheelPairTargetSupportForces>& WheelLoads(const PreloadSolution& solution) {
    return solution.input.blocks.front().wheel_pair_target_support_forces;
}

bool Held(const PreloadSolution& solution) {
    return std::ranges::all_of(
        solution.remaining_accelerations, [](const RemainingAcceleration& body) {
            return body.of_mass_center_in_world_meters_per_second_squared.norm() < 1e-7 &&
                   body.angular_in_world_radians_per_second_squared.norm() < 1e-7;
        });
}

// Down is +Z.
void ExpectAcceleration(const PreloadSolution& solution, const std::string& name,
                        const Vector3d& of_mass_center, const Vector3d& angular) {
    const auto& body = *std::ranges::find(solution.remaining_accelerations, name,
                                          &RemainingAcceleration::body_name);
    ExpectNear((body.of_mass_center_in_world_meters_per_second_squared - of_mass_center).norm(),
               0.0, 1e-9, name + ": linear acceleration");
    ExpectNear((body.angular_in_world_radians_per_second_squared - angular).norm(), 0.0, 1e-9,
               name + ": angular acceleration");
}

// Four legs leave one choice, the twist. The smallest forces are those linear in
// the leg positions.
void CheckFourLeggedBlock() {
    constexpr double a = 1.5, b = 0.8, mass = 400.0, weight = mass * kGravity;
    const Vector3d centre(0.3, -0.2, -0.6);
    const std::vector<Vector3d> legs{{a, b, 0.0}, {a, -b, 0.0}, {-a, b, 0.0}, {-a, -b, 0.0}};
    auto input = BlockOnSprings(mass, centre, legs);
    const auto solution = SolvePreload(input);
    Expect(Held(solution), "four legs balance the block");
    const auto share = [&](const Vector3d& leg) {
        return weight / 4.0 *
               (1.0 + centre.x() * leg.x() / (a * a) + centre.y() * leg.y() / (b * b));
    };
    for (std::size_t i = 0; i < legs.size(); ++i)
        ExpectNear(Lift(solution, "spring" + std::to_string(i)), share(legs[i]), 1e-9 * weight,
                   "the smallest leg forces are linear in the leg positions");

    // 2 mm lower, each spring already lifts with 2 kN. Stated values of what is
    // to be found, and of what plays no part at rest, change nothing.
    auto& block = input.blocks.front();
    block.mechanics.force_elements.series_spring_viscous_dampers.push_back(
        {"series", "leg0", "foot0", "vertical", {1e6, 1e4}});
    auto& state = std::get<cfg::WorldBodyInitialState>(block.free_bodies.front());
    state.world_pose.position_meters.z() = 0.002;
    const auto lower = SolvePreload(input);
    state.origin_velocity_in_world_meters_per_second = {3.0, -2.0, 1.0};
    state.angular_velocity_in_body_radians_per_second = {0.5, 4.0, -1.0};
    block.series_spring_viscous_dampers.push_back({"series", 700.0});
    block.translational_spring_dampers[1] = {"spring1", {0.0, 0.0, 5000.0}};
    const auto restated = SolvePreload(input);
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const std::string spring = "spring" + std::to_string(i);
        ExpectNear(Lift(lower, spring), share(legs[i]) - 2000.0, 1e-9 * weight,
                   "the nominal force supplies what the deformed spring leaves");
        Expect(Lift(restated, spring) == Lift(lower, spring),
               "stated rates, internal forces and unkept nominal forces have no influence");
    }
}

// A centre plate between two side bearers that keep the force stated for them. A force of zero
// is kept like any other.
void CheckKeptComponents() {
    constexpr double mass = 20000.0, weight = mass * kGravity;
    auto input = BlockOnSprings(mass, Vector3d::Zero(), {{0, -0.8, 0}, {0, 0, 0}, {0, 0.8, 0}});
    ExpectNear(Lift(SolvePreload(input), "spring1"), weight / 3.0, 1e-9 * weight,
               "three unset supports share the weight evenly");

    auto& bearers = input.blocks.front().translational_spring_dampers;
    for (const double lift : {16000.0, 0.0}) {
        bearers = {{"spring0", {0.0, 0.0, -lift}, {false, false, true}},
                   {"spring1", Vector3d::Zero()},
                   {"spring2", {0.0, 0.0, -lift}, {false, false, true}}};
        const auto solution = SolvePreload(input);
        Expect(Held(solution), "the centre plate balances the block between its bearers");
        for (const char* bearer : {"spring0", "spring2"})
            Expect(NominalForce(solution.input, bearer) == NominalForce(input, bearer),
                   "a bearer comes back as stated, with its marks");
        ExpectNear(Lift(solution, "spring1"), weight - 2.0 * lift, 1e-9 * weight,
                   "the centre plate carries the rest");
    }
    bearers.push_back({"bearer", Vector3d::Zero(), {false, false, true}});
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input); })
               .contains("'bearer'"),
           "a nominal force for no element is refused");
    bearers.erase(bearers.begin() + 1);
    bearers.pop_back();
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input); })
               .contains("'spring1'"),
           "an element without a nominal force is refused");
}

// Where an element has no stiffness, the force stated for it is neither sought nor changed. It
// acts on the block as given, and the guide beside it, which is stiff there, balances it.
void CheckGivenForce() {
    constexpr double mass = 400.0, weight = mass * kGravity, push = 1000.0;
    auto input = BlockOnSprings(mass, Vector3d::Zero(), {Vector3d::Zero()});
    auto& block = input.blocks.front();
    auto guide = VerticalSpring("guide", "leg0", "foot0");
    guide.parameters.stiffness_newtons_per_meter = {1e6, 0.0, 0.0};
    block.mechanics.force_elements.translational_spring_dampers.push_back(guide);
    block.translational_spring_dampers = {{"spring0", {push, 0.0, 7.0}}, {"guide", {9.0, 0.0, 0.0}}};
    const auto solution = SolvePreload(input);
    const auto& given = NominalForce(solution.input, "spring0")
                            .force_on_reference_end_in_reference_frame_newtons;
    const auto& guiding = NominalForce(solution.input, "guide")
                              .force_on_reference_end_in_reference_frame_newtons;
    Expect(given.x() == push && Held(solution), "a force without stiffness stays and is balanced");
    ExpectNear(guiding.x(), -push, 1e-9 * weight, "the guide pushes back");
    ExpectNear(Lift(solution, "spring0"), weight, 1e-9 * weight, "the spring carries the block");
}

void CheckPrescribedLoad() {
    auto input = BlockOnSprings(2.0, Vector3d::Zero(), {Vector3d::Zero()});
    const orvd::forces::TimeCurve load{orvd::forces::TimeInterpolation::kSmoothStep5,
                                        {{-1, 2}, {1, 6}}};
    input.blocks.front().mechanics.force_elements.prescribed_forces.push_back(
        {"push", "world", "block", {{0, 0, 1}, load}});
    const auto solution = SolvePreload(input);
    ExpectNear(Lift(solution, "spring0"), 2 * kGravity + 4, 1e-9,
               "preload balances the prescribed load at time zero");
}

void CheckPointPlaneContact() {
    auto input = EmptyInput();
    auto& block = AddInstance(input);
    block.mechanics.rigid_bodies.push_back(Body("point", 10.0, Vector3d::Zero()));
    block.free_bodies.push_back(AtWorld("point", {0, 0, 0.001}));
    block.mechanics.force_elements.point_plane_contacts.push_back(
        {"ground", "world", "point", {1e5, 5000, 1e-4, 1, 0.004}});
    ExpectAcceleration(SolvePreload(input), "point", {0, 0, -0.19}, Vector3d::Zero());
}

void CheckRevoluteSpringDamper() {
    auto input = BlockOnSprings(2.0, {0.3, 0, 0}, {{0.5, 0, 0}});
    auto& block = input.blocks.front();
    block.mechanics.rigid_bodies.front().moves_freely_in_world = false;
    block.free_bodies.clear();
    block.mechanics.revolute_joints.push_back({"hinge", "world", "block", Vector3d::UnitY()});
    block.revolute_joints.push_back({"hinge"});
    block.mechanics.force_elements.revolute_spring_dampers.push_back(
        {"return", "hinge", {4.0, 0.1, 0.25, 1.0}});

    auto& p = block.mechanics.force_elements.revolute_spring_dampers.front().parameters;
    for (double rate : {0.0, 1.0}) {
        if (rate != 0) {
            p.nominal_angle_radians = orvd::forces::TimeCurve{
                orvd::forces::TimeInterpolation::kNaturalCubic, {{-1, -0.75}, {1, 1.25}}};
            p.additional_torque_newton_meters = orvd::forces::TimeCurve{
                orvd::forces::TimeInterpolation::kSmoothStep5, {{-2, 0}, {2, 2}}};
        }
        const auto solution = SolvePreload(input);
        const double moment = 1.0 + 4.0 * 0.25 + 0.1 * rate;
        ExpectNear(Lift(solution, "spring0"), (2.0 * kGravity * 0.3 - moment) / 0.5, 1e-9,
                   "the initial torque includes the prescribed rate even with the arm at rest");
        const auto& elements = solution.input.blocks.front().mechanics.force_elements;
        const auto& [stiffness, damping, angle, torque] =
            elements.revolute_spring_dampers.at(0).parameters;
        Expect(stiffness == 4.0 && damping == 0.1 && angle == p.nominal_angle_radians &&
                   torque == p.additional_torque_newton_meters,
               "preload leaves the revolute spring-damper parameters unchanged");
    }
}

// A block hangs on two point-to-point springs, each 0.5 m longer than its nominal length.
void CheckHystereticSprings() {
    constexpr double mass = 100.0, weight = mass * kGravity, stretched = 0.5 * 600.0;
    auto input = EmptyInput();
    auto& block = AddInstance(input, "hung");
    block.mechanics.rigid_bodies.push_back(Body("hung/block", mass, Vector3d::Zero()));
    block.free_bodies.push_back(AtWorld("hung/block", Vector3d::Zero()));
    block.mechanics.fixed_frames.push_back({"hung/above", "world", {0.0, 0.0, -2.0}});
    // Between the instances as a coupler is, and within one.
    block.mechanics.force_elements.point_to_point_hysteretic_springs.push_back(
        {"hung/inner", "hung/block", "hung/above", {1.5, 600.0, 0.25, 1e-3}});
    input.connections.force_elements.point_to_point_hysteretic_springs.push_back(
        {"outer", "hung/above", "hung/block", {1.5, 600.0, 0.25, 1e-3}});
    const auto tension = [](const PreloadSolution& solution, const std::string& element) {
        return std::ranges::find(solution.input.blocks.front().point_to_point_hysteretic_springs,
                                 element,
                                 &cfg::PointToPointHystereticSpringNominalForce::element_name)
            ->axial_force_newtons;
    };
    auto& stated = block.point_to_point_hysteretic_springs;
    stated = {{"hung/inner", 7.0, false}, {"outer", -7.0, false}};
    auto solution = SolvePreload(input);
    Expect(Held(solution), "two springs along one line balance the block");
    for (const char* element : {"hung/inner", "outer"})
        ExpectNear(tension(solution, element), weight / 2.0 - stretched, 1e-9 * weight,
                   "each spring carries half the weight, with the force of its extension");

    const cfg::PointToPointHystereticSpringNominalForce kept{"outer", 40.0, true};
    stated = {{"hung/inner", 0.0, false}, kept};
    solution = SolvePreload(input);
    Expect(Held(solution) &&
               solution.input.blocks.front().point_to_point_hysteretic_springs.back() == kept,
           "a kept spring comes back as stated");
    ExpectNear(tension(solution, "hung/inner"), weight - 2.0 * stretched - 40.0, 1e-9 * weight,
               "the other spring carries the rest");

    input.connections.force_elements.point_to_point_hysteretic_springs.front()
        .parameters.stiffness_newtons_per_meter = 0.0;
    stated.back().kept_by_preload = false;
    solution = SolvePreload(input);
    Expect(Held(solution) && tension(solution, "outer") == 40.0,
           "a spring without stiffness keeps the force stated for it");
    ExpectNear(tension(solution, "hung/inner"), weight - stretched - 40.0, 1e-9 * weight,
               "the other spring carries the rest of that");
    stated.back().element_name = "rope";
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input); }).contains("'rope'"),
           "a nominal force for no spring is refused");
}

// One spring at 1 m from the mass centre, where a rigid link would let the block swing about
// it: f (1/m + 1/I) = g. The block's reference point is of no account.
void CheckUnbalancedBlock() {
    constexpr double mass = 100.0, weight = mass * kGravity;
    for (const Vector3d& centre : {Vector3d(0.0, 0.0, 0.0), Vector3d(0.4, -0.3, 1.2)}) {
        auto input = BlockOnSprings(mass, centre, {centre + Vector3d::UnitX()});
        input.blocks.front()
            .mechanics.rigid_bodies.front()
            .inertia_moments_about_center_of_mass_kilogram_square_meters.setConstant(3.0 * mass);
        const auto solution = SolvePreload(input);
        ExpectNear(Lift(solution, "spring0"), 0.75 * weight, 1e-9 * weight,
                   "the spring holds the block as a rigid link would");
        ExpectAcceleration(solution, "block", 0.25 * kGravity * Vector3d::UnitZ(),
                           0.25 * kGravity * Vector3d::UnitY());
    }
}

// Two blocks that only a spring between them holds fall side by side.
void CheckFallingBlocks() {
    auto input = EmptyInput();
    auto& block = AddInstance(input);
    for (const auto& [name, mass] : {std::pair{"heavy", 100.0}, std::pair{"light", 1.0}}) {
        block.mechanics.rigid_bodies.push_back(Body(name, mass, Vector3d::Zero()));
        block.free_bodies.push_back(AtWorld(name, Vector3d::Zero()));
    }
    block.mechanics.force_elements.translational_spring_dampers.push_back(
        VerticalSpring("spring", "heavy", "light"));
    block.translational_spring_dampers.push_back({"spring", Vector3d::Zero()});
    const auto solution = SolvePreload(input);
    ExpectNear(Lift(solution, "spring"), 0.0, 1e-9, "the spring between two falling blocks");
    for (const char* name : {"heavy", "light"})
        ExpectAcceleration(solution, name, kGravity * Vector3d::UnitZ(), Vector3d::Zero());
}

// An arm and a body that nothing holds up, and the ways the arm's hinge can be
// placed wrongly. The solver knows the hinge and the body under one name.
void CheckSystemWithoutUnknowns() {
    constexpr double mass = 3.0, arm = 0.7;
    auto input = EmptyInput();
    auto& root = AddInstance(input);
    root.mechanics.rigid_bodies.push_back(Body("a.hinge", mass, Vector3d::Zero()));
    root.free_bodies.push_back(AtWorld("a.hinge", Vector3d::Zero()));
    auto& block = AddInstance(input, "a");
    block.mechanics.rigid_bodies.push_back(Body("a/arm", mass, {arm, 0.0, 0.0}, false));
    block.mechanics.revolute_joints.push_back({"a/hinge", "world", "a/arm", Vector3d::UnitY()});
    const auto refused = [&] {
        return RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input); })
            .contains("a.hinge");
    };
    Expect(refused(), "a joint without a stated position is refused by name");
    block.prismatic_joints.push_back({"a/hinge", 0.0, 0.0});
    Expect(refused(), "a position of another kind of joint is refused");
    block.prismatic_joints.clear();
    block.revolute_joints = {{"a/hinge"}, {"a/hinge"}};
    Expect(refused(), "a position stated twice is refused");

    block.revolute_joints.pop_back();
    const auto solution = SolvePreload(input);
    // The arm's radius of gyration is 1 m.
    const double swing = kGravity * arm / (1.0 + arm * arm);
    ExpectAcceleration(solution, "a/arm", swing * arm * Vector3d::UnitZ(),
                       -swing * Vector3d::UnitY());
    ExpectAcceleration(solution, "a.hinge", kGravity * Vector3d::UnitZ(), Vector3d::Zero());
}

// A level spring cannot lift a slider, although its direction is off by rounding.
void CheckSpringWithoutEffect() {
    constexpr double mass = 100.0;
    auto input = EmptyInput();
    auto& block = AddInstance(input);
    block.mechanics.rigid_bodies.push_back(Body("slider", mass, Vector3d::Zero(), false));
    block.mechanics.fixed_frames.push_back(
        {"level", "slider", Vector3d::Zero(),
         Eigen::AngleAxisd(std::numbers::pi / 2.0, Vector3d::UnitY()).toRotationMatrix()});
    block.mechanics.prismatic_joints.push_back({"guide", "world", "slider", Vector3d::UnitZ()});
    block.mechanics.force_elements.translational_spring_dampers.push_back(
        VerticalSpring("spring", "level", "world"));
    block.translational_spring_dampers.push_back({"spring", Vector3d::Zero()});
    block.prismatic_joints.push_back({"guide", 0.0, 0.0});
    const auto solution = SolvePreload(input);
    Expect(Lift(solution, "spring") == 0.0, "a spring across the guide gets no force");
    ExpectAcceleration(solution, "slider", kGravity * Vector3d::UnitZ(), Vector3d::Zero());
}

// Two instances with the same local names, and a spring between them.
void CheckInstancesAndConnections() {
    constexpr double upper = 100.0 * kGravity, lower = 400.0 * kGravity;
    auto input = EmptyInput();
    for (const auto& [path, mass] : {std::pair{"a", 100.0}, std::pair{"b", 400.0}}) {
        auto& block = AddInstance(input, path);
        const std::string body = std::string(path) + "/body";
        block.mechanics.rigid_bodies.push_back(Body(body, mass, Vector3d::Zero()));
        block.mechanics.force_elements.translational_spring_dampers.push_back(
            VerticalSpring(std::string(path) + "/spring", body, "world"));
        block.translational_spring_dampers.push_back(
            {std::string(path) + "/spring", Vector3d::Zero()});
        block.free_bodies.push_back(AtWorld(body, Vector3d::Zero()));
    }
    input.connections.force_elements.translational_spring_dampers.push_back(
        VerticalSpring("link", "b/body", "a/body"));
    input.blocks.front().translational_spring_dampers.push_back({"link", Vector3d::Zero()});

    // a/spring - link = upper and b/spring + link = lower.
    const auto solution = SolvePreload(input);
    Expect(Held(solution), "the connection takes part in one common balance");
    const double link = (lower - upper) / 3.0;
    ExpectNear(Lift(solution, "link"), link, 1e-6,
               "the link carries the smallest solution's share");
    ExpectNear(Lift(solution, "a/spring"), upper + link, 1e-6, "instance a carries its own share");
    ExpectNear(Lift(solution, "b/spring"), lower - link, 1e-6, "instance b carries its own share");

    input.blocks[1].translational_spring_dampers = {
        {"b/spring", {0.0, 0.0, -500.0}, {false, false, true}}};
    ExpectNear(Lift(SolvePreload(input), "link"), lower - 500.0, 1e-6,
               "a kept element is found by its full address");
}

void AttachLoad(cfg::MechanicalAssemblyBlock& block, const std::string& body,
                const Vector3d& position, double mass) {
    block.mechanics.rigid_bodies.push_back(Body("load", mass, Vector3d::Zero()));
    block.mechanics.fixed_frames.push_back({"seat", body, position});
    block.mechanics.frame_pair_constraints.push_back(
        {.name = "hold",
         .first_frame_name = "seat",
         .second_frame_name = "load",
         .held_rotation = orvd::multibody_constraints::HeldRotation::kEverything});
}

void CheckLoadedBlock() {
    auto input = BlockOnSprings(100.0, Vector3d::Zero(), {{0, 0, 0}, {1, 0, 0}});
    auto& block = input.blocks.front();
    const Vector3d seat(0.5, 0.0, 0.0);
    AttachLoad(block, "block", seat, 300.0);
    block.free_bodies.push_back(AtWorld("load", seat));
    const auto solution = SolvePreload(input);
    Expect(Held(solution), "the springs hold both bodies through the constraint");
    ExpectNear(Lift(solution, "spring0"), 250.0 * kGravity, 1e-8, "block and half the load");
    ExpectNear(Lift(solution, "spring1"), 150.0 * kGravity, 1e-8, "the other half of the load");

    // Closing a 20 micrometre gap along the line of centres moves the lighter
    // block by 15 micrometres. The first spring then pulls back with 15 N.
    block.mechanics.force_elements.translational_spring_dampers.front()
        .parameters.stiffness_newtons_per_meter.x() = 1e6;
    auto& load = std::get<cfg::WorldBodyInitialState>(block.free_bodies.back());
    load.world_pose.position_meters.x() += 2e-5;
    load.origin_velocity_in_world_meters_per_second.x() = 1.0;
    const auto closed = SolvePreload(input);
    ExpectNear(NominalForce(closed.input, "spring0")
                   .force_on_reference_end_in_reference_frame_newtons.x(),
               15.0, 1e-8, "the preload is found at the closed pose");
    const auto& stated = std::get<cfg::WorldBodyInitialState>(
        closed.input.blocks.front().free_bodies.back());
    Expect(stated.world_pose.position_meters == load.world_pose.position_meters &&
               stated.origin_velocity_in_world_meters_per_second.x() == 1.0,
           "the recorded pose and velocity stay as stated");
    load.world_pose.position_meters.x() = seat.x() + 0.005;
    Expect(RefusalOf<orvd::multibody_constraints::StartOffConstraints>(
               [&] { (void)SolvePreload(input); }).contains("'hold along x'"),
           "a gap too large for rounding names the open constraint");
}

void CheckLoadedWheelset(const std::filesystem::path& root) {
    auto input = Wheelset(root, 1500.0, 0.0, 0.42);
    auto& block = input.blocks.front();
    auto& axle = std::get<cfg::FreeBodyStartupState>(block.free_bodies.front());
    axle.rotation_local_track_from_body = Eigen::Quaterniond::Identity();
    const Vector3d seat(0.0, 0.2, -0.1);
    AttachLoad(block, "axle", seat, 500.0);
    auto load = axle;
    load.body_name = "load";
    load.lateral_offset_in_local_track_frame_meters += seat.y();
    load.vertical_offset_in_local_track_frame_meters += seat.z();
    block.free_bodies.push_back(load);

    const auto solution = SolvePreload(input);
    Expect(Held(solution), "the wheels support both the axle and the offset load");
    const double datum = input.contact->wheel.wheel_lateral_datum_magnitude_meters;
    const double transfer = 500.0 * kGravity * seat.y() / (2.0 * datum);
    const auto& wheels = WheelLoads(solution).front();
    ExpectNear(wheels.left_support_force_newtons, 1000.0 * kGravity - transfer, 1e-8,
               "the offset load lightens the left wheel");
    ExpectNear(wheels.right_support_force_newtons, 1000.0 * kGravity + transfer, 1e-8,
               "the right wheel takes the balance");
}

void CheckWheelSupports(const std::filesystem::path& root) {
    constexpr double mass = 1500.0, weight = mass * kGravity;
    const double datum = Wheelset(root, mass, 0.0, 0.42)
                             .contact->wheel.wheel_lateral_datum_magnitude_meters;
    for (const double height : {0.42, 0.52}) {
        const auto solution = SolvePreload(Wheelset(root, mass, 0.15, height));
        Expect(WheelLoads(solution).size() == 1 && Held(solution) &&
                   WheelLoads(solution).front().station_reference_body_name == "axle",
               "two supports hold a wheelset, on the rail or above it");
        const auto& wheels = WheelLoads(solution).front();
        ExpectNear(wheels.left_support_force_newtons, weight / 2.0 * (1.0 - 0.15 / datum),
                   1e-9 * weight, "the left wheel carries less");
        ExpectNear(wheels.right_support_force_newtons, weight / 2.0 * (1.0 + 0.15 / datum),
                   1e-9 * weight, "the right wheel carries more");
    }
    const auto light = SolvePreload(Wheelset(root, mass, datum * (1.0 - 2e-10), 0.42));
    ExpectNear(WheelLoads(light).front().left_support_force_newtons, 1e-10 * weight,
               1e-13 * weight, "a lightly loaded wheel is still supported");
    for (const double centre : {datum, 1.2 * datum})
        Expect(RefusalOf<SolutionNotFound>([&] {
                   (void)SolvePreload(Wheelset(root, mass, centre, 0.42));
               }).contains("'left_wheel'"),
               "a wheel that would carry nothing, or pull, is refused by name");
    // Nothing keeps these from pitching about the axle, and a pulling wheel is refused as well.
    const auto pitching = [&](double centre) {
        auto wheelset = Wheelset(root, mass, centre, 0.42);
        auto& body = wheelset.blocks.front().mechanics.rigid_bodies.front();
        body.center_of_mass_in_body_frame_meters.x() = 0.1;
        return wheelset;
    };
    Expect(!Held(SolvePreload(pitching(0.0))), "a wheelset that starts to pitch is solved");
    Expect(RefusalOf<SolutionNotFound>([&] { (void)SolvePreload(pitching(1.2 * datum)); })
               .contains("'left_wheel'"),
           "a pulling wheel is refused out of balance");
}

cfg::MechanicalAssemblyInput DraftOf(const std::filesystem::path& root, const char* vehicle) {
    auto input = StandingDraft(root, vehicle);
    for (auto& record : input.blocks.front().translational_spring_dampers)
        record.force_on_reference_end_in_reference_frame_newtons.setZero();
    return input;
}

// Vertical nominal force by the part of the name that tells the suspension
// stage, every other component being zero, and one load for every wheel.
void CheckVehicle(const std::filesystem::path& root, const char* vehicle,
                  const std::vector<std::pair<std::string_view, double>>& vertical_by_stage,
                  double wheel_load) {
    const auto solution = SolvePreload(DraftOf(root, vehicle));
    const std::string name(vehicle);
    Expect(Held(solution), name + ": nothing accelerates");
    for (const auto& record : solution.input.blocks.front().translational_spring_dampers) {
        Vector3d expected = Vector3d::Zero();
        for (const auto& [stage, vertical] : vertical_by_stage)
            if (record.element_name.contains(stage)) expected.z() = vertical;
        const auto& force = record.force_on_reference_end_in_reference_frame_newtons;
        for (int axis = 0; axis < 3; ++axis)
            ExpectNear(force[axis], expected[axis], std::max(1e-8 * std::abs(expected[axis]), 1e-5),
                       name + ": " + record.element_name);
    }
    Expect(WheelLoads(solution).size() == 4, name + ": four wheel pairs");
    for (const auto& pair : WheelLoads(solution)) {
        const std::string wheels = name + ": " + pair.station_reference_body_name;
        ExpectNear(pair.left_support_force_newtons, wheel_load, 1e-8 * wheel_load, wheels);
        ExpectNear(pair.right_support_force_newtons, wheel_load, 1e-8 * wheel_load, wheels);
    }
}

constexpr double kOffset = 0.1;

cfg::VehicleRigidBodyDefinition& CarBodyOf(cfg::MechanicalAssemblyInput& input) {
    return *std::ranges::find(input.blocks.front().mechanics.rigid_bodies, "carbody",
                              &cfg::VehicleRigidBodyDefinition::name);
}

// With the car body's mass centre to the right, whichever way the frames of the model point.
cfg::MechanicalAssemblyInput EccentricDraftOf(const std::filesystem::path& root,
                                              const char* vehicle) {
    auto draft = DraftOf(root, vehicle);
    auto& body = CarBodyOf(draft);
    for (const auto& placed : draft.blocks.front().free_bodies)
        if (const auto& state = std::get<cfg::FreeBodyStartupState>(placed);
            state.body_name == body.name)
            body.center_of_mass_in_body_frame_meters +=
                state.rotation_local_track_from_body.conjugate() * Vector3d(0.0, kOffset, 0.0);
    return draft;
}

// A body beside the vehicle that nothing holds falls, and the vehicle is held as before.
void CheckFallingBodyBesideVehicle(const std::filesystem::path& root) {
    auto draft = DraftOf(root, "gz18");
    const auto alone = SolvePreload(draft);
    auto& block = draft.blocks.front();
    block.mechanics.rigid_bodies.push_back(Body("box", 50.0, Vector3d::Zero()));
    auto& placed = block.free_bodies.emplace_back(
        std::get<cfg::FreeBodyStartupState>(block.free_bodies.front()));
    std::get<cfg::FreeBodyStartupState>(placed).body_name = "box";
    const auto beside = SolvePreload(draft);
    Expect(std::ranges::equal(alone.input.blocks.front().translational_spring_dampers,
                              beside.input.blocks.front().translational_spring_dampers,
                              [](const auto& a, const auto& b) {
                                  return (a.force_on_reference_end_in_reference_frame_newtons -
                                          b.force_on_reference_end_in_reference_frame_newtons)
                                             .norm() < 1e-6;
                              }),
           "a falling box changes the preloads of the vehicle beside it");
    ExpectAcceleration(beside, "box", kGravity * Vector3d::UnitZ(), Vector3d::Zero());
}

// Load moves from the left wheels to the right ones.
void CheckEccentricCarBody(const std::filesystem::path& root, const char* vehicle) {
    auto draft = EccentricDraftOf(root, vehicle);
    const auto solution = SolvePreload(draft);
    double moment = 0.0;
    for (const auto& pair : WheelLoads(solution))
        moment += draft.contact->wheel.wheel_lateral_datum_magnitude_meters *
                  (pair.right_support_force_newtons - pair.left_support_force_newtons);
    const double expected = CarBodyOf(draft).mass_kilograms * kGravity * kOffset;
    const std::string name(vehicle);
    Expect(Held(solution), name + ": an eccentric car body is balanced");
    ExpectNear(moment, expected, 1e-6 * expected, name + ": the wheels cancel its roll moment");
}

// What SIMPACK 2021x finds for the eccentric GZ18 when one air spring keeps 2 kN along Y
// and 60 kN along Z and every other preload is calculated from zero.
void CheckKeptAirSpringAgainstSimpack(const std::filesystem::path& root) {
    auto draft = EccentricDraftOf(root, "gz18");
    *std::ranges::find(draft.blocks.front().translational_spring_dampers, "front_left_air_spring",
                       &cfg::TranslationalSpringDamperNominalForce::element_name) = {
        "front_left_air_spring", {999.0, 2000.0, 60000.0}, {false, true, true}};
    const auto solution = SolvePreload(draft);
    Expect(Held(solution), "the GZ18 is balanced with the two components the air spring keeps");
    const std::vector<std::pair<std::string_view, Vector3d>> simpack{
        {"front_left_air_spring", {0.0, 2000.0, 60000.0}},
        {"front_right_air_spring", {0.0, -2000.0, 89852.655}},
        {"front_leading_left_primary_suspension", {0.0, 0.0, -52200.4081875}},
        {"front_leading_right_primary_suspension", {0.0, 0.0, -66380.4193125}},
        {"front_trailing_left_primary_suspension", {0.0, 0.0, -52200.4081875}},
        {"front_trailing_right_primary_suspension", {0.0, 0.0, -66380.4193125}},
        {"rear_left_air_spring", {0.0, 0.0, 74079.7239474}},
        {"rear_right_air_spring", {0.0, 0.0, 75772.9310526}},
        {"rear_leading_left_primary_suspension", {0.0, 0.0, -58888.2770625}},
        {"rear_leading_right_primary_suspension", {0.0, 0.0, -59692.5504375}},
        {"rear_trailing_left_primary_suspension", {0.0, 0.0, -58888.2770625}},
        {"rear_trailing_right_primary_suspension", {0.0, 0.0, -59692.5504375}}};
    for (const auto& record : solution.input.blocks.front().translational_spring_dampers) {
        const auto found = std::ranges::find(simpack, record.element_name,
                                             &std::pair<std::string_view, Vector3d>::first);
        const Vector3d expected = found == simpack.end() ? Vector3d::Zero() : found->second;
        for (int axis = 0; axis < 3; ++axis)
            ExpectNear(record.force_on_reference_end_in_reference_frame_newtons[axis],
                       expected[axis], 1e-5, "SIMPACK: " + record.element_name);
    }
    for (const auto& pair : WheelLoads(solution)) {
        const bool front = pair.station_reference_body_name.starts_with("front");
        ExpectNear(pair.left_support_force_newtons, front ? 58798.3305718 : 67757.2975846, 1e-5,
                   "SIMPACK: left wheel load");
        ExpectNear(pair.right_support_force_newtons, front ? 77793.6569282 : 68834.6899154, 1e-5,
                   "SIMPACK: right wheel load");
    }
}

void CheckLibraryVehicles(const std::filesystem::path& root) {
    // GZ18 stands in its undeformed pose: each stage carries what is above it.
    constexpr double body = 30549.0 + 2.0, frames = 2.0 * 8900.0, axles = 4.0 * 1834.0 + 8.0;
    CheckVehicle(root, "gz18",
                 {{"air_spring", body * kGravity / 4.0},
                  {"primary_suspension", -(body + frames) * kGravity / 8.0}},
                 (body + frames + axles) * kGravity / 8.0);
    // IRW stands in the equilibrium pose of the SIMPACK model, whose preload
    // gives these forces; the reference ends are opposite.
    CheckVehicle(root, "irw",
                 {{"ps_spring", 21552.4276825313}, {"airspring", -25000.0 * kGravity / 4.0}},
                 49236.1053645);
    for (const char* vehicle : {"gz18", "irw"}) CheckEccentricCarBody(root, vehicle);
    CheckKeptAirSpringAgainstSimpack(root);

    auto unplaced = DraftOf(root, "irw");
    const std::string joint = unplaced.blocks.front().revolute_joints.back().joint_name;
    unplaced.blocks.front().revolute_joints.pop_back();
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(unplaced); }).contains(joint),
           "a draft that leaves a joint unplaced is refused by name");

    const auto vtt =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    const auto road_vehicle =
        orvd::vehicle_project::ResolveProjectAssemblyInput(vtt.model, kGravity, {}, {});
    Expect(RefusalOf<std::invalid_argument>([&] {
               (void)SolvePreload(road_vehicle);
           }).contains("tyre"),
           "a road vehicle is refused");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_preload DATA_ROOT\n");
        return 2;
    }
    CheckFourLeggedBlock();
    CheckKeptComponents();
    CheckGivenForce();
    CheckHystereticSprings();
    CheckPrescribedLoad();
    CheckPointPlaneContact();
    CheckRevoluteSpringDamper();
    CheckUnbalancedBlock();
    CheckFallingBlocks();
    CheckSystemWithoutUnknowns();
    CheckSpringWithoutEffect();
    CheckInstancesAndConnections();
    CheckLoadedBlock();
    CheckLoadedWheelset(argv[1]);
    CheckWheelSupports(argv[1]);
    CheckLibraryVehicles(argv[1]);
    CheckFallingBodyBesideVehicle(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS fixed-geometry preload\n");
    return 0;
}
