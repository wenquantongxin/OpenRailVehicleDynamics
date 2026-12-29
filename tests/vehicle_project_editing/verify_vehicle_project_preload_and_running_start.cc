#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/equilibrium/solve_running_start.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// The two solves of an editing session. GZ18 and IRW, drawn at rest without preloads, wheel
// loads and speeds, get back those of the library where they stand and pass their check; each
// solve is one step of the history. In a consist inside another project, with one car's preload
// kept, every car receives what was found for it. A force component that an element is set to
// keep stays as stated. Couplers drawn out of length carry no force after the preload. A
// project without wheels takes a preload as well. Other rails are those the start-up names.
// VTT, drawn at rest too high above its road, starts as the library has it. A solve that finds
// nothing, or a target load no rail offset carries, says so and changes nothing.

namespace {

using namespace orvd;
using editing_verification::Require;
using editing_verification::RequireCheckPasses;
using vehicle_project::ProjectInitialState;
using vehicle_project::VehicleProject;
using vehicle_project_editing::VehicleProjectEditingSession;

constexpr double kSpeed = 60.0 / 3.6;  // of the library's start-up states

VehicleProject Example(const std::filesystem::path& root, const char* model,
                       const char* simulation,
                       const char* run = "empty_rail.vehicle_project.json") {
    const auto templates = root / "apps/vehicle_modeling_web/project_templates";
    return VehicleProjectEditingSession::NewFromExample(
               root / "vehicle_library" / model, root, root, templates / run,
               configuration::ReadSimulationSettings(templates / simulation))
        .project();
}

void LeaveOutTheStart(ProjectInitialState& state) {
    for (auto& body : state.free_bodies) {
        body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second
            .setZero();
        body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second
            .setZero();
    }
    for (auto& joint : state.revolute_joints) joint.angular_rate_radians_per_second = 0.0;
    for (auto& spring : state.translational_spring_dampers)
        spring.force_on_reference_end_in_reference_frame_newtons.setZero();
    for (auto& carrier : state.contact_carriers)
        carrier.left_support_force_newtons = carrier.right_support_force_newtons = 0.0;
}

// The initial records of the root and of every instance.
bool SameStart(const VehicleProject& first, const VehicleProject& second) {
    const auto states = [](const VehicleProject& project) {
        return ResolveSubsystemInitialStates(ProjectModel(project));
    };
    return std::ranges::equal(states(first), states(second), [](const auto& a, const auto& b) {
        return a.instance_path == b.instance_path && a.initial_state == b.initial_state;
    });
}

void VerifyVehicle(const std::filesystem::path& root, const std::string& name) {
    const auto stored = Example(root, (name + "/subsystem.json").c_str(),
                                (name + ".simulation.json").c_str());
    auto drawn = stored;
    LeaveOutTheStart(drawn.initial_state);
    VehicleProjectEditingSession session(drawn, root);

    session.SolvePreload();
    const auto preloaded = session.project();
    const auto& held = preloaded.initial_state;
    Require(held.free_bodies == drawn.initial_state.free_bodies &&
                held.revolute_joints == drawn.initial_state.revolute_joints,
            name + ": the preload moved the vehicle");
    Require(std::ranges::equal(
                held.translational_spring_dampers,
                stored.initial_state.translational_spring_dampers,
                [](const auto& found, const auto& expected) {
                    return found.element_name == expected.element_name &&
                           (found.force_on_reference_end_in_reference_frame_newtons -
                            expected.force_on_reference_end_in_reference_frame_newtons)
                                   .norm() < 1e-6;
                }),
            name + ": the preloads differ from those of the library");
    Require(std::ranges::all_of(held.contact_carriers,
                                [](const auto& pair) {
                                    return pair.left_support_force_newtons > 0.0 &&
                                           pair.right_support_force_newtons > 0.0;
                                }),
            name + ": a wheel pair did not receive its loads");

    // The rails are shifted, not the vehicle. Shifted at rest, they let the wheels turn a
    // little faster than the library's, which were found rolling, as SIMPACK's do.
    session.SolveRunningStart(kSpeed);
    RequireCheckPasses(session, name + " ready to run");
    const auto& started = session.project().initial_state;
    const auto turning = [](const vehicle_project::FreeBodyInitialState& body) {
        return body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second;
    };
    Require(std::ranges::equal(
                started.free_bodies, stored.initial_state.free_bodies,
                [&](const auto& found, const auto& expected) {
                    return found.body_name == expected.body_name &&
                           found.position_meters == expected.position_meters &&
                           found.rotation_reference_from_body.coeffs() ==
                               expected.rotation_reference_from_body.coeffs() &&
                           (turning(found) - turning(expected)).norm() < 3e-5;
                }) &&
                started.contact_carriers == held.contact_carriers,
            name + ": the running start differs from that of the library");
    Require(started.translational_spring_dampers == held.translational_spring_dampers,
            name + ": the running start changed the preloads");

    Require(session.revision() == 2, name + ": a solve is not one edit");
    session.Undo();
    Require(SameStart(session.project(), preloaded), name + ": the running start is not undone");
    session.Undo();
    Require(SameStart(session.project(), drawn) && !session.can_undo(),
            name + ": the preload is not undone");
}

configuration::MechanicalAssemblyInput InputOf(const VehicleProject& project) {
    return vehicle_project::ResolveProjectAssemblyInput(
        {ProjectModel(project),
         ProjectRun(project, *project.gravitational_acceleration_meters_per_second_squared),
         {}},
        {});
}

void KeepSixtyKilonewtons(VehicleProjectEditingSession& session, const char* air_spring) {
    const vehicle_project::ElementReference spring{
        vehicle_project::ElementKind::kTranslationalSpringDamper, air_spring};
    Require(session.SetSubjectProperty(
                       spring, "initial_state.force_on_reference_end_in_reference_frame_newtons",
                       Eigen::Vector3d(7.0, 0.0, 60000.0))
                    .has_value() &&
                session.SetSubjectProperty(spring, "initial_state.components_kept_by_preload",
                                           vehicle_project_editing::PropertyToken{"z"})
                    .has_value(),
            "an air spring could not be set to keep a force");
}

// With the 60 kN it keeps, or with its quarter of the car, and without the 7 N it did not keep.
void RequireFrontLeftAirSpring(const ProjectInitialState& state, bool keeps,
                               const std::string& what) {
    const auto& spring = state.translational_spring_dampers.front();
    const auto& force = spring.force_on_reference_end_in_reference_frame_newtons;
    Require(spring.element_name == "front_left_air_spring" &&
                spring.components_kept_by_preload == std::array{false, false, keeps} &&
                (keeps ? force.z() == 60000.0 : std::abs(force.z() - 74926.3275) < 1e-6) &&
                std::abs(force.x()) < 1.0,
            what + ": the air spring does not have the force it should");
}

void VerifyKeptComponent(const std::filesystem::path& root) {
    VehicleProjectEditingSession session(
        Example(root, "gz18/subsystem.json", "gz18.simulation.json"), root);
    KeepSixtyKilonewtons(session, "front_left_air_spring");
    session.SolvePreload();
    session.SolveRunningStart(kSpeed);
    const auto running = session.project().initial_state;
    session.SolvePreload();
    const auto& held = session.project().initial_state;
    Require(held.free_bodies == running.free_bodies &&
                held.revolute_joints == running.revolute_joints,
            "the preload changed the pose or the speeds of a running vehicle");
    RequireFrontLeftAirSpring(held, true, "after both solves");
    for (int step = 0; step < 4; ++step) session.Undo();
    session.SolvePreload();
    RequireFrontLeftAirSpring(session.project().initial_state, false, "with the mark undone");
}

// Three cars are one instance beside a body of the root. The first block of the assembly,
// which holds the forces found between instances, is then not the one that declares them.
void VerifyConsist(const std::filesystem::path& root) {
    auto project = Example(root, "gz18/consists/three_car.json", "gz18.simulation.json");
    auto train = ProjectModel(project);
    for (auto& car : train.subsystems) LeaveOutTheStart(*car.model.initial_state);
    train.vehicle_definition.force_elements.series_spring_viscous_dampers.push_back(
        {"link", "car_1/rear_coupler_mount", "car_2/front_coupler_mount", "longitudinal", {1e6,
         1e4}});
    train.initial_state->series_spring_viscous_dampers.push_back({"link", 500.0});
    auto& mechanics = project.vehicle_definition;
    mechanics.force_elements.point_to_point_hysteretic_springs.clear();
    project.initial_state.point_to_point_hysteretic_springs.clear();
    mechanics.rigid_bodies.push_back(
        {.name = "platform",
         .mass_kilograms = 1.0,
         .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()});
    mechanics.weld_joints.push_back({"platform_weld", "world", "platform"});
    project.subsystems = {{"train", std::move(train)}};
    VehicleProjectEditingSession session(std::move(project), root);

    KeepSixtyKilonewtons(session, "train/car_2/front_left_air_spring");
    session.SolvePreload();
    for (const auto& car : session.project().subsystems.front().model.subsystems)
        RequireFrontLeftAirSpring(*car.model.initial_state, car.name == "car_2", car.name);

    const vehicle_project::ElementReference loaded{vehicle_project::ElementKind::kRigidBody,
                                                   "train/car_2/carbody"};
    Require(session.SetSubjectProperty(loaded, "center_of_mass_in_body_frame_meters",
                                       Eigen::Vector3d(0.0, 0.1, 0.0))
                .has_value(),
            "the car could not be loaded to one side");
    const auto before = InputOf(session.project());
    Require(before.blocks.front().instance_path.empty(), "the root is not the first block");
    const auto found = equilibrium::SolveRunningStart(before, kSpeed);
    session.SolveRunningStart(kSpeed);
    RequireCheckPasses(session, "the consist ready to run");

    const auto taken = InputOf(session.project());
    for (std::size_t i = 0; i < taken.blocks.size(); ++i) {
        const auto& [path, _, mechanics_, contact, free_bodies, revolute, ball, prismatic, series,
                     point_to_point, nominal, axial, tyres, loads] = taken.blocks[i];
        const auto& expected = found.blocks[i];
        Require(std::ranges::equal(free_bodies, expected.free_bodies,
                                   [](const auto& a, const auto& b) {
                                       return std::get<configuration::FreeBodyStartupState>(a) ==
                                              std::get<configuration::FreeBodyStartupState>(b);
                                   }) &&
                    revolute == expected.revolute_joints && ball == expected.ball_rpy_joints &&
                    prismatic == expected.prismatic_joints &&
                    nominal == expected.translational_spring_dampers &&
                    axial == expected.point_to_point_hysteretic_springs &&
                    loads == expected.wheel_pair_target_support_forces,
                "'" + path + "' did not receive what was found for it");
    }
    // The kept preload changes the loads of the second car's wheels, and so their rails and
    // speeds.
    const auto& cars = session.project().subsystems.front().model;
    const auto spin = [&](std::size_t car) {
        const auto& bodies = cars.subsystems[car].model.initial_state->free_bodies;
        return std::ranges::find(bodies, "front_leading_wheelset",
                                 &vehicle_project::FreeBodyInitialState::body_name)
            ->body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second.y();
    };
    Require(spin(1) != spin(0),
            "the cars do not differ, so that nothing would show a mistaken address");
    Require(cars.initial_state->series_spring_viscous_dampers.front() ==
                configuration::SeriesSpringViscousDamperForceState{"link", 0.0},
            "the force between two cars did not reach the instance that declares it");
}

// Nothing holds the car body up. The rest of the vehicle is held, and all of it is taken.
void VerifyUnsprungCarBody(const std::filesystem::path& root) {
    auto unsprung = Example(root, "gz18/subsystem.json", "gz18.simulation.json");
    double rest = 0.0;
    for (const auto& body : unsprung.vehicle_definition.rigid_bodies)
        if (!body.name.contains("carbody")) rest += body.mass_kilograms;
    for (auto& spring : unsprung.vehicle_definition.force_elements.translational_spring_dampers)
        if (spring.name.ends_with("air_spring")) {
            spring.parameters.stiffness_newtons_per_meter.z() = 0.0;
        }
    for (auto& stated : unsprung.initial_state.translational_spring_dampers)
        if (stated.element_name.ends_with("air_spring"))
            stated.force_on_reference_end_in_reference_frame_newtons.z() = 0.0;
    const double gravity = *unsprung.gravitational_acceleration_meters_per_second_squared;
    VehicleProjectEditingSession session(std::move(unsprung), root);
    const auto largest = session.SolvePreload();
    const auto& linear = largest.of_mass_center_meters_per_second_squared;
    Require(linear.body_name.contains("carbody") && std::abs(linear.magnitude - gravity) < 1e-9,
            "the car body does not fall");
    for (const auto& pair : session.project().initial_state.contact_carriers)
        Require(std::abs(pair.left_support_force_newtons - rest * gravity / 8.0) < 1e-6 &&
                    std::abs(pair.right_support_force_newtons - rest * gravity / 8.0) < 1e-6,
                "the wheels do not carry what is left on them");
}

// A body hangs on a spring in a project that has neither wheels nor rails.
void VerifyWithoutWheels(const std::filesystem::path& root) {
    auto project = vehicle_project::ReadVehicleProjectFile(
        {root / "apps/vehicle_modeling_web/project_templates", "single_body"}, root);
    project.initial_state.free_bodies.front().position_meters.setZero();
    project.vehicle_definition.force_elements.translational_spring_dampers.push_back(
        {.name = "spring",
         .reference_frame_name = "body",
         .opposite_frame_name = "world",
         .parameters = {.stiffness_newtons_per_meter = Eigen::Vector3d::Constant(1e6)}});
    project.initial_state.translational_spring_dampers.push_back(
        {"spring", Eigen::Vector3d::Zero()});
    const double weight = project.vehicle_definition.rigid_bodies.front().mass_kilograms *
                          *project.gravitational_acceleration_meters_per_second_squared;
    VehicleProjectEditingSession session(std::move(project), root);
    session.SolvePreload();
    RequireCheckPasses(session, "a body on a preloaded spring");
    Require((session.project()
                 .initial_state.translational_spring_dampers.front()
                 .force_on_reference_end_in_reference_frame_newtons +
             weight * Eigen::Vector3d::UnitZ())
                    .norm() < 1e-9 * weight,
            "the spring does not carry the body");
}

void VerifyRoadVehicle(const std::filesystem::path& root) {
    const auto stored = Example(root, "vtt/subsystem.json", "vtt.simulation.json",
                                "empty_road.vehicle_project.json");
    auto drawn = stored;
    LeaveOutTheStart(drawn.initial_state);
    drawn.initial_state.free_bodies.front().position_meters.z() -= 0.01;
    drawn.initial_state.tyre_lateral_forces.back().lateral_force_newtons = 1000.0;
    VehicleProjectEditingSession session(drawn, root);
    session.SolveRunningStart(6.0);
    RequireCheckPasses(session, "VTT ready to run");

    const auto near = [](const auto& found, const auto& expected, auto value) {
        return std::ranges::equal(found, expected, [&](const auto& a, const auto& b) {
            return (value(a) - value(b)).norm() < 1e-9;
        });
    };
    const auto scalar = [](double value) { return Eigen::Matrix<double, 1, 1>(value); };
    const auto& started = session.project().initial_state;
    const auto& expected = stored.initial_state;
    using Body = vehicle_project::FreeBodyInitialState;
    Require(near(started.free_bodies, expected.free_bodies,
                 [](const Body& body) { return body.position_meters; }) &&
                near(started.free_bodies, expected.free_bodies,
                     [](const Body& body) {
                         return body
                             .body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second;
                     }) &&
                near(started.prismatic_joints, expected.prismatic_joints,
                     [&](const auto& joint) { return scalar(joint.displacement_meters); }) &&
                near(started.revolute_joints, expected.revolute_joints,
                     [&](const auto& joint) {
                         return scalar(joint.angular_rate_radians_per_second);
                     }) &&
                near(started.tyre_lateral_forces, expected.tyre_lateral_forces,
                     [&](const auto& tyre) { return scalar(tyre.lateral_force_newtons); }) &&
                started.translational_spring_dampers == expected.translational_spring_dampers,
            "the running start of VTT differs from that of the library");
    session.Undo();
    Require(session.project().initial_state == drawn.initial_state && !session.can_undo(),
            "the running start of VTT is not one edit");
}

std::array<double, 2> CouplerForces(const VehicleProject& project) {
    const auto assembled = configuration::AssembleMechanicalSystem(InputOf(project));
    const auto& system = assembled.vehicle_system->system();
    std::array<forces::PointToPointHystereticSpringObservation, 2> couplers;
    assembled.vehicle_system->force_plan().CalcPointToPointHystereticSpringObservations(
        system.GetMultibodyComponentView(*assembled.initial_context, system.multibody_component())
            .context(),
        assembled.initial_context->nominal_forces(), couplers);
    return {couplers[0].force_newtons, couplers[1].force_newtons};
}

// The middle car body stands 1 mm back, which pulls the front coupler with 8 kN and pushes the
// rear one. Standing balanced, also after saving and opening, leaves no force in either.
void VerifyCouplers(const std::filesystem::path& root, const std::filesystem::path& directory) {
    constexpr double back = 1e-3, drawn_force = 8e6 * back;
    VehicleProjectEditingSession session(
        Example(root, "gz18/consists/three_car.json", "gz18.simulation.json"), root);
    const auto couplers = [&]() -> const auto& {
        return session.project().initial_state.point_to_point_hysteretic_springs;
    };
    const vehicle_project::ElementReference carbody{vehicle_project::ElementKind::kRigidBody,
                                                    "car_2/carbody"};
    auto position = session.project()
                        .subsystems[1]
                        .model.initial_state->free_bodies.front()
                        .position_meters;
    position.x() -= back;
    Require(session.SetSubjectProperty(carbody, "initial_state.position_meters", position)
                .has_value(),
            "the middle car body could not be moved");
    const auto drawn = CouplerForces(session.project());
    Require(std::abs(drawn[0] - drawn_force) < 1e-6 && std::abs(drawn[1] + drawn_force) < 1e-6,
            "the couplers are not drawn out of length");

    session.SolvePreload();
    const auto found = couplers();
    Require(std::abs(found[0].axial_force_newtons + drawn_force) < 1e-6 &&
                std::abs(found[1].axial_force_newtons - drawn_force) < 1e-6,
            "the preloads of the couplers do not cancel the forces of their lengths");
    const auto& spring =
        session.project().subsystems[1].model.initial_state->translational_spring_dampers.front();
    Require((spring.force_on_reference_end_in_reference_frame_newtons -
             Eigen::Vector3d(185e3 * back, 0.0, 74926.3275))
                    .norm() < 1e-6,
            "the air spring of the middle car does not balance with the couplers");

    const vehicle_project::VehicleProjectFileLocation file{directory, "preloaded"};
    vehicle_project::WriteVehicleProjectFile(session.project(), file);
    const auto reopened = vehicle_project::ReadVehicleProjectFile(file, root);
    Require(reopened.initial_state == session.project().initial_state,
            "the preloads of the couplers changed on their way to a file");
    for (const double force : CouplerForces(reopened))
        Require(std::abs(force) < 1e-6, "a coupler carries a force after the preload");

    session.SolveRunningStart(kSpeed);
    RequireCheckPasses(session, "the consist with preloaded couplers");
    Require(couplers() == found, "the running start changed the preloads of the couplers");

    // With one coupler set to keep the force it needs, only the other is found.
    session.Undo();
    session.Undo();
    const vehicle_project::ElementReference front{
        vehicle_project::ElementKind::kPointToPointHystereticSpring, "coupler_12"};
    Require(couplers()[0].axial_force_newtons == 0.0 &&
                session.SetSubjectProperty(front, "initial_state.axial_force_newtons", -drawn_force)
                    .has_value() &&
                session.SetSubjectProperty(front, "initial_state.kept_by_preload",
                                           vehicle_project_editing::PropertyToken{"yes"})
                    .has_value(),
            "a coupler could not be set to keep its preload");
    session.SolvePreload();
    Require(couplers()[0] == configuration::PointToPointHystereticSpringNominalForce{
                                 "coupler_12", -drawn_force, true} &&
                std::abs(couplers()[1].axial_force_newtons - drawn_force) < 1e-6,
            "the kept preload of a coupler did not stay");

    // With both set to keep none, they pull the middle car forward with 16 kN. What is left over
    // accelerates each car as one body.
    session.Undo();
    for (const char* coupler : {"coupler_12", "coupler_23"}) {
        const vehicle_project::ElementReference kept{
            vehicle_project::ElementKind::kPointToPointHystereticSpring, coupler};
        Require(session.SetSubjectProperty(kept, "initial_state.axial_force_newtons", 0.0)
                        .has_value() &&
                    session.SetSubjectProperty(kept, "initial_state.kept_by_preload",
                                               vehicle_project_editing::PropertyToken{"yes"})
                        .has_value(),
                "a coupler could not be set to keep no preload");
    }
    const auto largest = session.SolvePreload();
    double car_mass = 0.0;
    for (const auto& body : session.project().subsystems[1].model.vehicle_definition.rigid_bodies)
        car_mass += body.mass_kilograms;
    const auto& linear = largest.of_mass_center_meters_per_second_squared;
    Require(linear.body_name.starts_with("car_2/") &&
                std::abs(linear.magnitude - 2.0 * drawn_force / car_mass) < 1e-9 &&
                largest.angular_radians_per_second_squared.magnitude < 1e-9,
            "the car between two pulling couplers does not accelerate as one body");
}

// Rails of another name: the start-up of the project names them.
void VerifyOtherRails(const std::filesystem::path& root) {
    const auto example = Example(root, "gz18/subsystem.json", "gz18.simulation.json");
    auto section = example.track->cross_section;
    section.rail_profile = wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        wheel_rail_contact::ProfileRole::kRail, "other_rail",
        auto(section.rail_profile).authored_lateral_meters(),
        auto(section.rail_profile).authored_vertical_meters());
    VehicleProjectEditingSession session(example, root);
    session.ReplaceTrackCrossSection(section);
    RequireCheckPasses(session, "GZ18 on other rails");
    session.SolveRunningStart(kSpeed);
    RequireCheckPasses(session, "GZ18 started on other rails");
    Require(vehicle_project::GenerateResolvedStartupState(session.project())
                    .wheel_rail_binding.rail_profile_identifier == "other_rail",
            "the start-up does not name the rails there are");
}

void VerifyRefusals(const std::filesystem::path& root) {
    const auto refused = [&](const VehicleProject& project,
                             const std::function<void(VehicleProjectEditingSession&)>& solve,
                             std::string_view reason) {
        VehicleProjectEditingSession session(project, root);
        // A step that can be redone stays so.
        session.ReplaceTrackCrossSection(project.track->cross_section);
        session.Undo();
        const auto revision = session.revision();
        std::string said;
        try {
            solve(session);
        } catch (const std::exception& refusal) {
            said = refusal.what();
        }
        Require(said.contains(reason), "expected '" + std::string(reason) + "', got: " + said);
        Require(vehicle_project_comparison::SameProject(project, session.project()) &&
                    session.revision() == revision && !session.can_undo() && session.can_redo(),
                "a solve that found nothing changed the session: " + said);
    };
    const auto preload = [](auto& session) { session.SolvePreload(); };
    const auto start = [](auto& session) { session.SolveRunningStart(kSpeed); };

    const auto example = Example(root, "gz18/subsystem.json", "gz18.simulation.json");
    auto sideways = example;
    auto& bodies = sideways.vehicle_definition.rigid_bodies;
    std::ranges::find(bodies, "carbody", &configuration::VehicleRigidBodyDefinition::name)
        ->center_of_mass_in_body_frame_meters.y() = 2.0;
    refused(sideways, preload, "本次求得的车轮支承力未全部满足受压要求。工程未修改。");
    auto overloaded = example;
    overloaded.initial_state.contact_carriers.front().left_support_force_newtons = 1e9;
    refused(overloaded, start, "which do not reach the target");
    refused(example, [](auto& session) { session.SolveRunningStart(0.0); },
            "a vehicle starts to run at a positive speed");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_preload_and_running_start DATA_ROOT "
                     "WORK_DIRECTORY\n");
        return 2;
    }
    try {
        VerifyVehicle(argv[1], "gz18");
        VerifyVehicle(argv[1], "irw");
        VerifyKeptComponent(argv[1]);
        VerifyConsist(argv[1]);
        VerifyCouplers(argv[1], argv[2]);
        VerifyUnsprungCarBody(argv[1]);
        VerifyWithoutWheels(argv[1]);
        VerifyOtherRails(argv[1]);
        VerifyRoadVehicle(argv[1]);
        VerifyRefusals(argv[1]);
        std::puts("preload and running start of vehicle projects passed");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "preload and running start of vehicle projects: %s\n", error.what());
        return 1;
    }
}
