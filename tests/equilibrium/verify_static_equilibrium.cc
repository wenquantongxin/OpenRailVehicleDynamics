// Where a vehicle comes to rest: an arm on a spring in closed form, GZ18 empty
// and loaded, IRW against the pose its SIMPACK model settles in, a consist and an
// axle held by springs.

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>

#include "equilibrium/equilibrium_fixtures.h"
#include "orvd/equilibrium/solve_preload.h"
#include "orvd/equilibrium/solve_static_equilibrium.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"

namespace {

using namespace orvd::test;
using orvd::equilibrium::SolveStaticEquilibrium;
using orvd::wheel_rail_contact::WheelSide;

double Weight(const cfg::VehicleDefinition& mechanics) {
    double mass = 0.0;
    for (const auto& body : mechanics.rigid_bodies) mass += body.mass_kilograms;
    return mass * kGravity;
}

// Assembles what the solver returned and lets go of it. Nothing may start to
// move, and the contact has to confirm the returned load of every wheel.
void ExpectAtRest(const cfg::MechanicalAssemblyInput& settled, const std::string& name) {
    const auto assembled = cfg::AssembleMechanicalModel(settled);
    const auto& model = assembled->model();
    const auto& system = assembled->system();
    std::optional<orvd::track_geometry::TrackGeometry> line;
    if (settled.track) line.emplace(cfg::BuildTrackGeometry(settled.track->geometry));
    std::vector<cfg::ResolvedBodyPlacement> placements;
    const auto context =
        cfg::PlaceMechanicalInitialState(settled, line ? &*line : nullptr, placements)
            .MakeInitialRuntimeContext(*assembled);
    const int nq = model.num_generalized_positions(), nv = model.num_generalized_velocities();
    Eigen::VectorXd state(system.continuous_state_size()), rates(state.size());
    system.CopyContinuousState(*context, state);
    state.segment(nq, nv).setZero();
    system.SetContinuousState(*context, state);
    assembled->compiled_plan().CalcStateTimeDerivatives(*context, rates);

    double weight = 0.0;
    for (const auto& block : settled.blocks) weight += Weight(block.mechanics);
    const auto multibody =
        system.GetMultibodyComponentView(*context, system.multibody_component());
    Eigen::MatrixXd mass(nv, nv);
    model.CalcGeneralizedMassMatrix(multibody.context(), mass);
    ExpectNear((mass * rates.segment(nq, nv)).lpNorm<Eigen::Infinity>(), 0.0, 1e-8 * weight,
               name + ": no body or joint starts to move");
    Expect(rates.tail(state.size() - nq - nv).isZero(0.0), name + ": no series force builds up");

    const auto* contact = assembled->wheel_rail_contact_force_plan();
    if (!contact) return;
    const auto count = static_cast<std::size_t>(contact->interface_count());
    std::vector<orvd::multibody_model::AppliedBodyWrench> wrenches(count);
    std::vector<orvd::forces::WheelRailContactInterfaceObservation> seen(count);
    contact->CalcAppliedForcesAndObservations(
        multibody.context(), *contact->CreateWorkspace(),
        context->wheel_rail_projection_station_hints_meters(), wrenches, seen);
    std::map<std::string, cfg::WheelPairTargetSupportForces> returned;
    for (const auto& block : settled.blocks)
        for (const auto& pair : block.wheel_pair_target_support_forces)
            returned[cfg::SolverObjectName(pair.station_reference_body_name)] = pair;
    std::map<std::string, std::string> body_of_carrier;
    for (int i = 0; i < contact->carrier_count(); ++i)
        body_of_carrier[contact->carrier_definition(i).carrier_name] =
            contact->carrier_definition(i).body_name;
    for (std::size_t i = 0; i < count; ++i) {
        const auto& wheel = contact->interface_definition(static_cast<int>(i));
        const auto& pair = returned[body_of_carrier.at(wheel.carrier_name)];
        ExpectNear(wheel.side == WheelSide::kLeft ? pair.left_support_force_newtons
                                                  : pair.right_support_force_newtons,
                   seen[i].vertical_support_force_on_wheel_newtons, 1e-9 * weight,
                   name + ": the returned load of " + wheel.interface_name);
    }
}

const cfg::FreeBodyStartupState& OnTrack(const cfg::MechanicalAssemblyInput& input,
                                         const std::string& body_name) {
    for (const auto& placed : input.blocks.front().free_bodies)
        if (const auto& body = std::get<cfg::FreeBodyStartupState>(placed);
            body.body_name == body_name)
            return body;
    throw std::logic_error("no body " + body_name);
}

// A spring that stays vertical holds an arm by its tip. The arm turns until
// sin(angle) = m g c / (k a^2), here through 30 degrees.
void CheckArmOnSpring() {
    constexpr double mass = 20.0, centre = 0.5, tip = 1.0;
    auto input = EmptyInput();
    auto& block = AddInstance(input, "a");
    block.mechanics.rigid_bodies.push_back(Body("a/arm", mass, {centre, 0.0, 0.0}, false));
    block.mechanics.revolute_joints.push_back({"a/hinge", "world", "a/arm", Vector3d::UnitY()});
    block.mechanics.fixed_frames.push_back({"a/tip", "a/arm", {tip, 0.0, 0.0}});
    block.mechanics.fixed_frames.push_back({"a/post", "world", {tip, 0.0, 0.0}});
    auto spring = VerticalSpring("a/spring", "a/post", "a/tip");
    spring.stiffness_newtons_per_meter.z() = 2.0 * mass * kGravity * centre / (tip * tip);
    block.mechanics.translational_spring_dampers.push_back(spring);
    block.revolute_joints.push_back({"a/hinge"});
    const auto refusal = [&] {
        return RefusalOf<std::exception>([&] { (void)SolveStaticEquilibrium(input); });
    };
    Expect(refusal().contains("'a/spring'"), "an element without a nominal force is refused");

    block.translational_spring_dampers.push_back({"a/spring", Vector3d::Zero()});
    const auto settled = SolveStaticEquilibrium(input);
    ExpectAtRest(settled, "arm");
    ExpectNear(settled.blocks.front().revolute_joints.front().position_radians,
               -std::numbers::pi / 6.0, 1e-12, "the arm sinks to its closed-form angle");

    block.mechanics.rigid_bodies.push_back(Body("a/stone", 1.0, Vector3d::Zero()));
    block.free_bodies.push_back(AtWorld("a/stone", Vector3d::Zero()));
    const auto falling = refusal();
    Expect(falling.contains("'a/stone' still lacks") && falling.contains("N along z"),
           "what falls freely is refused by name and direction");
}

void CheckPreloadedBlock() {
    auto input = BlockOnSprings(
        400.0, {0.3, -0.2, -0.6},
        {{1.5, 0.8, 0.0}, {1.5, -0.8, 0.0}, {-1.5, 0.8, 0.0}, {-1.5, -0.8, 0.0}});
    input.blocks.front().translational_spring_dampers =
        orvd::equilibrium::SolvePreload(input).nominal_forces;
    const auto settled = SolveStaticEquilibrium(input);
    const auto& pose =
        std::get<cfg::WorldBodyInitialState>(settled.blocks.front().free_bodies.front()).world_pose;
    Expect(pose.position_meters.norm() < 1e-13 &&
               pose.rotation_reference_from_body.vec().norm() < 1e-13,
           "a preloaded body is already at rest");
}

// A stone placed on a falling track, in a spring so stiff that it sinks by 10 nm.
// Its track coordinates have to keep even the part of that along the track.
void CheckStoneOnGrade(const std::filesystem::path& root) {
    auto input = EmptyInput();
    input.track = StraightTrack(root);
    input.track->geometry.vertical_profile = {
        {orvd::track_geometry::ConstantGradeSegment{2000.0, -0.005}}, {}};
    const Vector3d post = cfg::BuildTrackGeometry(input.track->geometry)
                              .EvaluateTrackFrame(5.0)
                              .pose()
                              .origin_in_inertial_meters();
    auto& block = AddInstance(input);
    block.uses_track_coordinates = true;
    block.mechanics.rigid_bodies.push_back(Body("stone", 1.0, Vector3d::Zero()));
    block.free_bodies.push_back(
        cfg::FreeBodyStartupState{.body_name = "stone", .track_station_meters = 5.0});
    block.mechanics.fixed_frames.push_back({"post", "world", post});
    auto spring = VerticalSpring("spring", "post", "stone");
    spring.stiffness_newtons_per_meter.setConstant(1e9);
    block.mechanics.translational_spring_dampers.push_back(spring);
    block.translational_spring_dampers.push_back({"spring", Vector3d::Zero()});
    ExpectAtRest(SolveStaticEquilibrium(input), "stone on a grade");
}

void CheckGz18(const std::filesystem::path& root) {
    const auto draft = StandingDraft(root, "gz18");
    const double weight = Weight(draft.blocks.front().mechanics);
    const auto empty = SolveStaticEquilibrium(draft);
    ExpectAtRest(empty, "gz18");
    const auto sink = [&](const cfg::MechanicalAssemblyInput& settled, const std::string& body) {
        return OnTrack(settled, body).vertical_offset_in_local_track_frame_meters -
               OnTrack(draft, body).vertical_offset_in_local_track_frame_meters;
    };
    // The drawn pose is free of deformation. Only the contact gives way.
    for (const auto& body : draft.blocks.front().free_bodies) {
        const auto& name = std::get<cfg::FreeBodyStartupState>(body).body_name;
        ExpectNear(sink(empty, name), sink(empty, "carbody"), 1e-11,
                   "gz18 sinks as one: " + name);
    }
    for (const auto& pair : empty.blocks.front().wheel_pair_target_support_forces) {
        ExpectNear(pair.left_support_force_newtons, weight / 8.0, 1e-9 * weight,
                   "gz18: an eighth on every left wheel");
        ExpectNear(pair.right_support_force_newtons, weight / 8.0, 1e-9 * weight,
                   "gz18: an eighth on every right wheel");
    }
    Expect(RefusalOf<std::invalid_argument>([&] { (void)cfg::AssembleMechanicalSystem(empty); })
               .contains("positive initial longitudinal velocity"),
           "a vehicle at rest is no start-up state");

    // What plays no part at rest leaves the pose alone. What belongs to a later
    // run is returned as it was.
    auto running = LibraryVehicle(root, "gz18");
    for (auto& element : running.blocks.front().series_spring_viscous_dampers)
        element.reference_end_axial_force_newtons = 700.0;
    const std::vector<double> stations{0.0, 2000.0}, aside{3e-3, 3e-3}, down{5e-3, 5e-3};
    running.track->irregularity =
        std::make_shared<orvd::wheel_rail_contact::TrackIrregularityField>(stations, aside,
                                                                           stations, down);
    const auto stopped = SolveStaticEquilibrium(running);
    const auto speed = [](const cfg::MechanicalAssemblyInput& vehicle) {
        return OnTrack(vehicle, "carbody")
            .body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second.x();
    };
    Expect(stopped.track->irregularity == running.track->irregularity &&
               speed(stopped) == speed(running),
           "irregularities and speeds are returned as stated");
    Expect(stopped.contact->rail_profile_reference_vertical_offset_meters == 0.0 &&
               std::ranges::all_of(stopped.blocks.front().series_spring_viscous_dampers,
                                   [](const auto& element) {
                                       return element.reference_end_axial_force_newtons == 0.0;
                                   }),
           "the rail offset and the series forces are returned as zero");
    for (const auto& body : draft.blocks.front().free_bodies) {
        const auto& name = std::get<cfg::FreeBodyStartupState>(body).body_name;
        Expect(sink(stopped, name) == sink(empty, name), "only the pose matters: " + name);
    }

    // 12 t more in the car body press its four air springs of 230 kN/m.
    auto heavier = draft;
    auto& bodies = heavier.blocks.front().mechanics.rigid_bodies;
    std::ranges::find(bodies, "carbody", &cfg::VehicleRigidBodyDefinition::name)->mass_kilograms +=
        12000.0;
    const auto loaded = SolveStaticEquilibrium(heavier);
    ExpectAtRest(loaded, "loaded gz18");
    ExpectNear(sink(loaded, "carbody") - sink(loaded, "front_bogie_frame"),
               12000.0 * kGravity / (4.0 * 230e3), 1e-9, "gz18: the air springs give way");

    auto beside = draft;
    for (auto& body : beside.blocks.front().free_bodies)
        std::get<cfg::FreeBodyStartupState>(body).lateral_offset_in_local_track_frame_meters += 1.0;
    Expect(!RefusalOf<std::runtime_error>([&] { (void)SolveStaticEquilibrium(beside); }).empty(),
           "a vehicle beside its track finds no rest");
}

// The library keeps IRW in the pose its SIMPACK model settles in. The vehicle has
// to find back to it from a disordered one. Its contact model lets the wheels
// sink 21 nm less than SIMPACK's, and nothing holds it along the track.
void CheckIrw(const std::filesystem::path& root) {
    const auto reference = StandingDraft(root, "irw");
    auto disordered = reference;
    double sign = 1.0;
    for (auto& placed : disordered.blocks.front().free_bodies) {
        auto& body = std::get<cfg::FreeBodyStartupState>(placed);
        sign = -sign;
        body.track_station_meters += 3e-3 * sign;
        body.lateral_offset_in_local_track_frame_meters += 4e-3 * sign;
        body.vertical_offset_in_local_track_frame_meters += -5e-3 + 5e-3 * sign;
        body.rotation_local_track_from_body =
            Eigen::AngleAxisd(4e-3 * sign, Vector3d(1.0, 2.0, -1.5).normalized()) *
            body.rotation_local_track_from_body;
    }
    const auto settled = SolveStaticEquilibrium(disordered);
    ExpectAtRest(settled, "irw");
    const double moved = OnTrack(settled, "carbody").track_station_meters -
                         OnTrack(reference, "carbody").track_station_meters;
    for (const auto& placed : reference.blocks.front().free_bodies) {
        const auto& expected = std::get<cfg::FreeBodyStartupState>(placed);
        const auto& found = OnTrack(settled, expected.body_name);
        const std::string body = "irw: " + expected.body_name;
        ExpectNear(found.track_station_meters - moved, expected.track_station_meters, 1e-11,
                   body + " along the track");
        ExpectNear(found.lateral_offset_in_local_track_frame_meters,
                   expected.lateral_offset_in_local_track_frame_meters, 1e-11, body + " across it");
        ExpectNear(found.vertical_offset_in_local_track_frame_meters,
                   expected.vertical_offset_in_local_track_frame_meters, 2.1e-8,
                   body + " in height");
        ExpectNear(found.rotation_local_track_from_body.angularDistance(
                       expected.rotation_local_track_from_body),
                   0.0, 1e-11, body + " in direction");
    }

    // Off centre, the frames move by less than the track projection resolves,
    // and their stiff traction rods still have to find balance as returned.
    auto off_centre = reference;
    auto& bodies = off_centre.blocks.front().mechanics.rigid_bodies;
    std::ranges::find(bodies, "carbody", &cfg::VehicleRigidBodyDefinition::name)
        ->center_of_mass_in_body_frame_meters.y() += 0.1;
    ExpectAtRest(SolveStaticEquilibrium(off_centre), "irw off centre");
}

// Three coupled cars, the middle one loaded off centre. Nothing holds them along
// the track. The couplers therefore end up free of force, and each car stands on
// its own wheels.
void CheckConsist(const std::filesystem::path& root) {
    const auto consist = orvd::vehicle_project::ReadProjectDocument(
        root / "vehicle_library/gz18/consists/three_car.json", {});
    auto single = LibraryVehicle(root, "gz18");
    auto input = orvd::vehicle_project::ResolveProjectAssemblyInput(
        consist.model, kGravity, std::move(single.track), std::move(single.contact));
    for (auto& block : input.blocks)
        for (auto& body : block.mechanics.rigid_bodies)
            if (body.name == "car_2/carbody") {
                body.mass_kilograms += 12000.0;
                body.center_of_mass_in_body_frame_meters.y() += 0.1;
            }
    const auto settled = SolveStaticEquilibrium(input);
    ExpectAtRest(settled, "consist");
    for (const auto& block : settled.blocks) {
        double carried = 0.0;
        for (const auto& pair : block.wheel_pair_target_support_forces)
            carried += pair.left_support_force_newtons + pair.right_support_force_newtons;
        ExpectNear(carried, Weight(block.mechanics), 1e-2,
                   block.instance_path + " carries its own weight");
    }
}

// An axle held by springs at both ends. When the left one pulls, the axle rests
// on its right wheel alone.
void CheckLiftedWheel(const std::filesystem::path& root) {
    auto input = Wheelset(root, 1500.0, 0.0, 0.42);
    auto& block = input.blocks.front();
    for (const auto& [side, y] : {std::pair{"left", -1.0}, std::pair{"right", 1.0}}) {
        const std::string name(side);
        block.mechanics.fixed_frames.push_back({name + "_end", "axle", {0.0, y, 0.0}});
        block.mechanics.fixed_frames.push_back({name + "_post", "world", {5.0, y, -0.42}});
        auto spring = VerticalSpring(name + "_spring", name + "_post", name + "_end");
        spring.stiffness_newtons_per_meter.setConstant(1e6);
        block.mechanics.translational_spring_dampers.push_back(spring);
        block.translational_spring_dampers.push_back({spring.name, Vector3d::Zero()});
    }
    ExpectAtRest(SolveStaticEquilibrium(input), "axle in slack springs");
    block.translational_spring_dampers.front()
        .force_on_reference_end_in_reference_frame_newtons.z() = 20000.0;
    Expect(RefusalOf<std::runtime_error>([&] { (void)SolveStaticEquilibrium(input); })
               .contains("'left_wheel'"),
           "a wheel that carries nothing is refused by name");
}

void CheckRoadVehicle(const std::filesystem::path& root) {
    const auto vtt =
        orvd::vehicle_project::ReadProjectDocument(root / "vehicle_library/vtt/subsystem.json", {});
    const auto input =
        orvd::vehicle_project::ResolveProjectAssemblyInput(vtt.model, kGravity, {}, {});
    Expect(RefusalOf<std::invalid_argument>([&] {
               (void)SolveStaticEquilibrium(input);
           }).contains("tyre"),
           "a road vehicle is refused");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: verify_static_equilibrium DATA_ROOT\n");
        return 2;
    }
    CheckArmOnSpring();
    CheckPreloadedBlock();
    CheckStoneOnGrade(argv[1]);
    CheckGz18(argv[1]);
    CheckIrw(argv[1]);
    CheckConsist(argv[1]);
    CheckLiftedWheel(argv[1]);
    CheckRoadVehicle(argv[1]);
    if (failure_count != 0) return 1;
    std::printf("PASS static equilibrium\n");
    return 0;
}
