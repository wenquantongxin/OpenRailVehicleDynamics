// The fixed-geometry preload: closed-form statics of small systems, and the GZ18
// and IRW vehicles from drafts that state nothing but poses.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <Eigen/Dense>

#include "configuration/standard_gauge_fixture.h"
#include "installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/equilibrium/solve_preload.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

namespace cfg = orvd::configuration;
using Eigen::Vector3d;
using orvd::equilibrium::GeneralizedForceImbalance;
using orvd::equilibrium::PreloadSolution;
using orvd::equilibrium::SolvePreload;
using enum orvd::multibody_model::MechanicalCoordinateKind;

constexpr double kGravity = 9.81;
constexpr double kUnused = std::numeric_limits<double>::quiet_NaN();
int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (!condition) {
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    }
}

void ExpectNear(double actual, double expected, double tolerance, const std::string& description) {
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

cfg::VehicleRigidBodyDefinition Body(const std::string& name, double mass, const Vector3d& centre,
                                     bool free = true) {
    return {.name = name,
            .moves_freely_in_world = free,
            .mass_kilograms = mass,
            .center_of_mass_in_body_frame_meters = centre,
            .inertia_moments_about_center_of_mass_kilogram_square_meters =
                Vector3d::Constant(mass)};
}

cfg::WorldBodyInitialState AtWorld(const std::string& name, const Vector3d& position) {
    return {{name, position, Eigen::Quaterniond::Identity()}, Vector3d::Zero(), Vector3d::Zero()};
}

cfg::VehicleTranslationalSpringDamperDefinition VerticalSpring(const std::string& name,
                                                               const std::string& on_body,
                                                               const std::string& support) {
    return {.name = name,
            .reference_frame_name = on_body,
            .opposite_frame_name = support,
            .stiffness_newtons_per_meter = {0.0, 0.0, 1e6}};
}

cfg::MechanicalAssemblyInput EmptyInput() {
    cfg::MechanicalAssemblyInput input{};
    input.gravitational_acceleration_meters_per_second_squared = kGravity;
    return input;
}

cfg::MechanicalAssemblyBlock& AddInstance(cfg::MechanicalAssemblyInput& input,
                                          const std::string& path = {}) {
    auto& block = input.blocks.emplace_back();
    block.instance_path = path;
    block.mechanics.vehicle_name = "preload fixture";
    block.mechanics.mechanical_definition_identifier = "preload_fixture";
    return block;
}

// A free block at the world origin on vertical springs. Each spring reaches from
// the block to the world point it coincides with in that pose.
cfg::MechanicalAssemblyInput BlockOnSprings(double mass, const Vector3d& centre,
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
    }
    return input;
}

// The upward force of a spring on the body at its reference end.
double Lift(const PreloadSolution& solution, const std::string& element) {
    const auto& record =
        *std::ranges::find(solution.nominal_forces, element,
                           &cfg::TranslationalSpringDamperNominalForce::element_name);
    return -record.force_on_reference_end_in_reference_frame_newtons.z();
}

double Missing(const PreloadSolution& solution, const std::string& owner,
               orvd::multibody_model::MechanicalCoordinateKind kind, int component) {
    for (const GeneralizedForceImbalance& imbalance : solution.imbalances)
        if (imbalance.owner_name == owner && imbalance.coordinate_kind == kind &&
            imbalance.velocity_component == component)
            return imbalance.missing_generalized_force;
    return 0.0;
}

// Four legs leave one choice, the twist. The smallest forces are those linear in
// the leg positions.
void CheckFourLeggedBlock() {
    constexpr double a = 1.5, b = 0.8, mass = 400.0, weight = mass * kGravity;
    const Vector3d centre(0.3, -0.2, -0.6);
    const std::vector<Vector3d> legs{{a, b, 0.0}, {a, -b, 0.0}, {-a, b, 0.0}, {-a, -b, 0.0}};
    auto input = BlockOnSprings(mass, centre, legs);
    const auto solution = SolvePreload(input);
    Expect(solution.unknown_count == 4 && solution.rank == 3 && solution.imbalances.empty(),
           "four legs balance the block with one redundancy");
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
    block.mechanics.series_spring_viscous_dampers.push_back(
        {"series", "leg0", "foot0", "vertical", 1e6, 1e4});
    auto& state = std::get<cfg::WorldBodyInitialState>(block.free_bodies.front());
    state.world_pose.position_meters.z() = 0.002;
    const auto lower = SolvePreload(input);
    state.origin_velocity_in_world_meters_per_second = {3.0, -2.0, 1.0};
    state.angular_velocity_in_body_radians_per_second = {0.5, 4.0, -1.0};
    block.series_spring_viscous_dampers.push_back({"series", 700.0});
    block.translational_spring_dampers.push_back({"spring1", {10.0, 20.0, 5000.0}});
    const auto restated = SolvePreload(input);
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const std::string spring = "spring" + std::to_string(i);
        ExpectNear(Lift(lower, spring), share(legs[i]) - 2000.0, 1e-9 * weight,
                   "the nominal force supplies what the deformed spring leaves");
        Expect(Lift(restated, spring) == Lift(lower, spring),
               "stated rates, internal forces and unkept nominal forces have no influence");
    }
}

// A centre plate between two side bearers that are set to 16 kN.
void CheckKeptElements() {
    constexpr double mass = 20000.0, weight = mass * kGravity;
    auto input = BlockOnSprings(mass, Vector3d::Zero(), {{0, -0.8, 0}, {0, 0, 0}, {0, 0.8, 0}});
    const auto free = SolvePreload(input);
    ExpectNear(Lift(free, "spring1"), weight / 3.0, 1e-9 * weight,
               "three unset supports share the weight evenly");

    for (const char* bearer : {"spring0", "spring2"})
        input.blocks.front().translational_spring_dampers.push_back({bearer, {0.0, 0.0, -16000.0}});
    const std::vector<std::string> kept{"spring0", "spring2"};
    const auto solution = SolvePreload(input, kept);
    Expect(solution.unknown_count == 1 && solution.rank == 1 && solution.imbalances.empty() &&
               Lift(solution, "spring0") == 16000.0 && Lift(solution, "spring2") == 16000.0,
           "the side bearers keep their stated force");
    ExpectNear(Lift(solution, "spring1"), weight - 32000.0, 1e-9 * weight,
               "the centre plate carries the rest");

    const std::vector<std::string> unknown{"bearer"}, unstated{"spring1"};
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input, unknown); })
               .contains("'bearer'"),
           "a kept name that is no element is refused");
    Expect(RefusalOf<std::invalid_argument>([&] { (void)SolvePreload(input, unstated); })
               .contains("'spring1'"),
           "a kept element without a stated force is refused");
}

// One spring at 1 m from the mass centre can meet either the force or the moment.
void CheckLeastImbalance() {
    constexpr double mass = 100.0, weight = mass * kGravity;
    const auto solution = SolvePreload(BlockOnSprings(mass, Vector3d::Zero(), {{1.0, 0.0, 0.0}}));
    ExpectNear(Lift(solution, "spring0"), weight / 2.0, 1e-9 * weight,
               "force and moment over 1 m count alike");
    Expect(solution.imbalances.size() == 2, "two equations stay out of balance");
    ExpectNear(Missing(solution, "block", kFreeTranslation, 2), -weight / 2.0, 1e-9 * weight,
               "half the weight still has to be lifted, against +Z");
    ExpectNear(Missing(solution, "block", kFreeQuaternion, 1), -weight / 2.0, 1e-9 * weight,
               "the spring's moment about +Y still has to be cancelled");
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
    Expect(solution.unknown_count == 0 && solution.rank == 0 && solution.imbalances.size() == 2,
           "nothing can hold a bare arm or body");
    ExpectNear(Missing(solution, "a/hinge", kRevolute, 0), mass * kGravity * arm, 1e-9,
               "the hinge lacks the moment of the weight");
    ExpectNear(Missing(solution, "a.hinge", kFreeTranslation, 2), -mass * kGravity, 1e-9,
               "the body lacks its weight");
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
    block.mechanics.translational_spring_dampers.push_back(
        VerticalSpring("spring", "level", "world"));
    block.prismatic_joints.push_back({"guide", 0.0, 0.0});
    const auto solution = SolvePreload(input);
    Expect(solution.unknown_count == 1 && solution.rank == 0 && Lift(solution, "spring") == 0.0,
           "a spring across the guide gets no force");
    ExpectNear(Missing(solution, "guide", kPrismatic, 0), -mass * kGravity, 1e-9,
               "the guide still lacks the whole weight");
}

// Two instances with the same local names, and a spring between them.
void CheckInstancesAndConnections() {
    constexpr double upper = 100.0 * kGravity, lower = 400.0 * kGravity;
    auto input = EmptyInput();
    for (const auto& [path, mass] : {std::pair{"a", 100.0}, std::pair{"b", 400.0}}) {
        auto& block = AddInstance(input, path);
        const std::string body = std::string(path) + "/body";
        block.mechanics.rigid_bodies.push_back(Body(body, mass, Vector3d::Zero()));
        block.mechanics.translational_spring_dampers.push_back(
            VerticalSpring(std::string(path) + "/spring", body, "world"));
        block.free_bodies.push_back(AtWorld(body, Vector3d::Zero()));
    }
    input.connections.translational_spring_dampers.push_back(
        VerticalSpring("link", "b/body", "a/body"));

    // a/spring - link = upper and b/spring + link = lower.
    const auto solution = SolvePreload(input);
    Expect(solution.unknown_count == 3 && solution.rank == 2 && solution.imbalances.empty(),
           "the connection takes part in one common balance");
    const double link = (lower - upper) / 3.0;
    ExpectNear(Lift(solution, "link"), link, 1e-6,
               "the link carries the smallest solution's share");
    ExpectNear(Lift(solution, "a/spring"), upper + link, 1e-6, "instance a carries its own share");
    ExpectNear(Lift(solution, "b/spring"), lower - link, 1e-6, "instance b carries its own share");

    input.blocks[1].translational_spring_dampers.push_back({"b/spring", {0.0, 0.0, -500.0}});
    const std::vector<std::string> kept{"b/spring"};
    ExpectNear(Lift(SolvePreload(input, kept), "link"), lower - 500.0, 1e-6,
               "a kept element is found by its full address");
}

cfg::MechanicalAssemblyTrack StraightTrack(const std::filesystem::path& root) {
    return {cfg::LoadTrackGeometryRecordFromJsonFile(
                root / "track_library/geometries/straight_level_2000m.json"),
            orvd::test::LoadStandardGaugeCrossSection(root), nullptr};
}

// A wheelset whose mass centre lies to the right, its left interface declared
// first, at a given height of the axle above the rail.
cfg::MechanicalAssemblyInput Wheelset(const std::filesystem::path& root, double mass,
                                      double centre_to_the_right, double height) {
    using orvd::wheel_rail_contact::WheelSide;
    auto input = EmptyInput();
    input.track = StraightTrack(root);
    auto& block = AddInstance(input);
    block.uses_track_coordinates = true;
    block.mechanics.rigid_bodies.push_back(Body("axle", mass, {0.0, centre_to_the_right, 0.0}));
    cfg::FreeBodyStartupState state{.body_name = "axle", .track_station_meters = 5.0};
    state.vertical_offset_in_local_track_frame_meters = -height;
    state.rotation_local_track_from_body = Eigen::AngleAxisd(0.7, Vector3d::UnitY());
    block.free_bodies.push_back(state);
    block.contact = cfg::VehicleContactDeclaration{
        .carriers = {{"carrier", "axle"}},
        .interfaces = {{"left_wheel", "carrier", "axle", WheelSide::kLeft, {}},
                       {"right_wheel", "carrier", "axle", WheelSide::kRight, {}}}};
    auto contact = orvd::test::ReferenceContact(root, "gz18");
    contact.wheel.wheel_lateral_datum_magnitude_meters = 0.75;
    input.contact = cfg::MechanicalContactSettings{contact.wheel, contact.computation, {}, kUnused};
    return input;
}

void CheckWheelSupports(const std::filesystem::path& root) {
    constexpr double mass = 1500.0, weight = mass * kGravity, datum = 0.75;
    for (const double height : {0.42, 0.52}) {
        const auto solution = SolvePreload(Wheelset(root, mass, 0.15, height));
        Expect(solution.support_forces.size() == 1 && solution.unknown_count == 2 &&
                   solution.rank == 2 && solution.imbalances.empty() &&
                   solution.support_forces.front().station_reference_body_name == "axle",
               "two supports hold a wheelset, on the rail or above it");
        const auto& wheels = solution.support_forces.front();
        ExpectNear(wheels.left_support_force_newtons, weight / 2.0 * (1.0 - 0.15 / datum),
                   1e-9 * weight, "the left wheel carries less");
        ExpectNear(wheels.right_support_force_newtons, weight / 2.0 * (1.0 + 0.15 / datum),
                   1e-9 * weight, "the right wheel carries more");
    }
    const auto light = SolvePreload(Wheelset(root, mass, datum * (1.0 - 2e-10), 0.42));
    ExpectNear(light.support_forces.front().left_support_force_newtons, 1e-10 * weight,
               1e-13 * weight, "a lightly loaded wheel is still supported");
    for (const double centre : {datum, 1.2 * datum})
        Expect(RefusalOf<std::runtime_error>([&] {
                   (void)SolvePreload(Wheelset(root, mass, centre, 0.42));
               }).contains("'left_wheel'"),
               "a wheel that would carry nothing, or pull, is refused by name");
}

cfg::MechanicalAssemblyInput DraftOf(const std::filesystem::path& root, const char* vehicle) {
    const auto directory = root / "vehicle_library" / vehicle;
    auto input = orvd::test::ContactAssemblyInput(
        cfg::LoadVehicleDefinitionFromJsonFile(directory / "vehicle_definition.json"),
        cfg::LoadResolvedStartupStateFromJsonFile(directory /
                                                  "startup_states/moving_startup_60kmh.json"),
        orvd::test::ReferenceContact(root, vehicle), StraightTrack(root));
    auto& block = input.blocks.front();
    block.translational_spring_dampers.clear();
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
    input.contact->rail_profile_reference_vertical_offset_meters = kUnused;
    return input;
}

// Vertical nominal force by the part of the name that tells the suspension
// stage, every other component being zero, and one load for every wheel.
void CheckVehicle(const std::filesystem::path& root, const char* vehicle, int unknown_count,
                  int rank,
                  const std::vector<std::pair<std::string_view, double>>& vertical_by_stage,
                  double wheel_load) {
    const auto solution = SolvePreload(DraftOf(root, vehicle));
    const std::string name(vehicle);
    Expect(solution.unknown_count == unknown_count && solution.rank == rank, name + ": redundancy");
    Expect(solution.imbalances.empty(), name + ": every equation is met");
    for (const auto& record : solution.nominal_forces) {
        Vector3d expected = Vector3d::Zero();
        for (const auto& [stage, vertical] : vertical_by_stage)
            if (record.element_name.contains(stage)) expected.z() = vertical;
        const auto& force = record.force_on_reference_end_in_reference_frame_newtons;
        for (int axis = 0; axis < 3; ++axis)
            ExpectNear(force[axis], expected[axis], std::max(1e-8 * std::abs(expected[axis]), 1e-5),
                       name + ": " + record.element_name);
    }
    Expect(solution.support_forces.size() == 4, name + ": four wheel pairs");
    for (const auto& pair : solution.support_forces) {
        const std::string wheels = name + ": " + pair.station_reference_body_name;
        ExpectNear(pair.left_support_force_newtons, wheel_load, 1e-8 * wheel_load, wheels);
        ExpectNear(pair.right_support_force_newtons, wheel_load, 1e-8 * wheel_load, wheels);
    }
}

// Moving the car body's mass centre to the right moves load from the left
// wheels to the right ones, whichever way the frames of the model point.
void CheckEccentricCarBody(const std::filesystem::path& root, const char* vehicle) {
    constexpr double offset = 0.1;
    auto draft = DraftOf(root, vehicle);
    auto& block = draft.blocks.front();
    auto& body = *std::ranges::find(block.mechanics.rigid_bodies, "carbody",
                                    &cfg::VehicleRigidBodyDefinition::name);
    for (const auto& placed : block.free_bodies)
        if (const auto& state = std::get<cfg::FreeBodyStartupState>(placed);
            state.body_name == body.name)
            body.center_of_mass_in_body_frame_meters +=
                state.rotation_local_track_from_body.conjugate() * Vector3d(0.0, offset, 0.0);

    const auto solution = SolvePreload(draft);
    double moment = 0.0;
    for (const auto& pair : solution.support_forces)
        moment += draft.contact->wheel.wheel_lateral_datum_magnitude_meters *
                  (pair.right_support_force_newtons - pair.left_support_force_newtons);
    const double expected = body.mass_kilograms * kGravity * offset;
    const std::string name(vehicle);
    Expect(solution.imbalances.empty(), name + ": an eccentric car body is balanced");
    ExpectNear(moment, expected, 1e-6 * expected, name + ": the wheels cancel its roll moment");
}

void CheckLibraryVehicles(const std::filesystem::path& root) {
    // GZ18 stands in its undeformed pose: each stage carries what is above it.
    constexpr double body = 30549.0 + 2.0, frames = 2.0 * 8900.0, axles = 4.0 * 1834.0 + 8.0;
    CheckVehicle(root, "gz18", 52, 43,
                 {{"air_spring", body * kGravity / 4.0},
                  {"primary_suspension", -(body + frames) * kGravity / 8.0}},
                 (body + frames + axles) * kGravity / 8.0);
    // IRW stands in the equilibrium pose of the SIMPACK model, whose preload
    // gives these forces; the reference ends are opposite.
    CheckVehicle(root, "irw", 72, 39,
                 {{"ps_spring", 21552.4276825313}, {"airspring", -25000.0 * kGravity / 4.0}},
                 49236.1053645);
    for (const char* vehicle : {"gz18", "irw"}) CheckEccentricCarBody(root, vehicle);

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
    CheckKeptElements();
    CheckLeastImbalance();
    CheckSystemWithoutUnknowns();
    CheckSpringWithoutEffect();
    CheckInstancesAndConnections();
    CheckWheelSupports(argv[1]);
    CheckLibraryVehicles(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS fixed-geometry preload\n");
    return 0;
}
