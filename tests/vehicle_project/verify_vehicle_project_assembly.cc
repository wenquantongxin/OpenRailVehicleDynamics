#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

#include <omp.h>

#include "../installation/consumer/contact_assembly_input.h"
#include "orvd/configuration/assemble_vehicle_multibody_model.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_track_irregularity_field.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/integrators/system_continuous_state_advancer.h"
#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "simulation_settings_example.h"

namespace {
using namespace orvd;
using configuration::AssembledVehicleSystem;
using system_assembly::SystemRuntimeContext;
using vehicle_project::VehicleProject;

void Require(bool condition, const std::string& message) {
    if (!condition)
        throw std::runtime_error(message);
}

void RequireSameBits(const Eigen::VectorXd& actual, const Eigen::VectorXd& expected,
                     const std::string& what) {
    Require(actual.size() == expected.size() &&
                (actual.size() == 0 ||
                 std::memcmp(actual.data(), expected.data(), actual.size() * sizeof(double)) == 0),
            what);
}

void VerifyFreeFall(VehicleProject project, const vehicle_project::ProjectTrack& track,
                    const std::filesystem::path& data_root) {
    auto& body = project.initial_state.free_bodies.front();
    const Eigen::Vector3d position(302.0, 0.4, -1.2), velocity(-2.0, 3.0, 0.5);
    body.position_meters = position;
    body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second = velocity;
    body.rotation_reference_from_body = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d angular(0.2, -0.3, 0.7);
    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second = angular;
    auto world = vehicle_project::AssembleVehicleProject(project, nullptr);
    const auto declared = configuration::DescribeIntegrationStates(project.vehicle_definition);
    Require(declared == configuration::IntegrationStateFamilies{.translation = 1, .quaternion = 1} &&
                declared == configuration::DescribeIntegrationStates(world.vehicle_system().system()),
            "one free body must contribute one translation block and one quaternion block");
    auto& context = world.initial_context();
    Require(world.vehicle_system().wheel_rail_contact_force_plan() == nullptr &&
                context.generalized_positions().tail<3>() == position &&
                context.generalized_velocities().tail<3>() == velocity &&
                context.generalized_velocities().head<3>() ==
                    body.rotation_reference_from_body * angular,
            "free body did not start at its stated world position and inertial velocity");
    const auto& system = world.vehicle_system();
    integrators::SystemContinuousStateAdvancer advance(
        system.system(), system.compiled_plan(), context,
        integrators::SystemIntegrationConfiguration{
            integrators::CvodeBdf2Configuration{integrators::ContinuousStateErrorTolerances(
                1e-11, Eigen::VectorXd::Constant(system.system().continuous_state_size(), 1e-11))}},
        integrators::NoCallTimeAppliedForces{});
    constexpr double time = 0.5;
    advance.AdvanceTo(time);
    const Eigen::Vector3d acceleration(
        0, 0, *project.gravitational_acceleration_meters_per_second_squared);
    Require(
        (context.generalized_positions().tail<3>() -
         (position + time * velocity + 0.5 * time * time * acceleration))
                    .norm() < 1e-8 &&
            (context.generalized_velocities().tail<3>() - (velocity + time * acceleration)).norm() <
                1e-8,
        "free fall differs from the analytic position or velocity");

    project.track = track;
    project.initial_state.reference_frame = vehicle_project::InitialStateReferenceFrame::kTrack;
    const auto tracked = vehicle_project::AssembleVehicleProject(
        project,
        vehicle_project::ResolveProjectIrregularity(track.irregularity, data_root, {}));
    const auto frame = configuration::BuildTrackGeometry(track.geometry)
                           .EvaluateTrackFrame(position.x()).pose();
    const auto& rotation = frame.rotation_inertial_from_track();
    const auto& initial = tracked.initial_context();
    const Eigen::Quaterniond orientation =
        Eigen::Quaterniond(rotation) * body.rotation_reference_from_body;
    Eigen::VectorXd expected(7);
    expected << orientation.w(), orientation.x(), orientation.y(), orientation.z(),
        frame.origin_in_inertial_meters() +
            rotation * Eigen::Vector3d(0, position.y(), position.z());
    RequireSameBits(initial.generalized_positions(), expected,
                    "contact-free body in the track frame");
    Eigen::VectorXd expected_velocity(6);
    expected_velocity << orientation * angular, rotation * velocity;
    RequireSameBits(initial.generalized_velocities(), expected_velocity,
                    "track/body velocity bases");
    Require(tracked.vehicle_system().wheel_rail_contact_force_plan() == nullptr, "free fall gained contact");

    project.initial_state.free_bodies.clear();
    project.vehicle_definition.rigid_bodies.clear();
    Require(configuration::DescribeIntegrationStates(project.vehicle_definition) ==
                configuration::IntegrationStateFamilies{},
            "empty mechanics must have no integration states");
    project.visual_definition.reset();
    project.track->geometry.start_track_station_meters = 120;
    const auto empty_line = configuration::BuildTrackGeometry(project.track->geometry);
    vehicle_project_editing::VehicleProjectEditingSession empty(std::move(project), data_root);
    const auto report = empty.CheckMechanics();
    Require(report.refusals.empty(), report.refusals.empty() ? "" : report.refusals.front().reason);
    const auto& grid = empty.preview()->grid_frame.value();
    const auto origin = empty_line.EvaluateTrackFrame(120).pose();
    Require(grid.origin_in_inertial_meters() == origin.origin_in_inertial_meters() &&
                grid.rotation_inertial_from_track() == origin.rotation_inertial_from_track(),
            "with no free bodies the grid must use the start of the line");
}

void CompareMechanicalState(const SystemRuntimeContext& actual,
                            const SystemRuntimeContext& reference) {
    RequireSameBits(actual.generalized_positions(), reference.generalized_positions(),
                    "generalized positions");
    RequireSameBits(actual.generalized_velocities(), reference.generalized_velocities(),
                    "generalized velocities");
    RequireSameBits(actual.series_spring_damper_forces(), reference.series_spring_damper_forces(),
                    "series force states");
    RequireSameBits(actual.nominal_forces(), reference.nominal_forces(), "nominal forces");
}

std::vector<forces::WheelRailContactInterfaceObservation> ContactObservations(
    const AssembledVehicleSystem& assembled, SystemRuntimeContext& context) {
    const auto& plan = *assembled.wheel_rail_contact_force_plan();
    auto workspace = plan.CreateWorkspace();
    std::vector<multibody_model::AppliedBodyWrench> wrenches(plan.body_wrench_count());
    std::vector<forces::WheelRailContactInterfaceObservation> observations(plan.interface_count());
    const auto view = assembled.system().GetMultibodyComponentView(
        context, assembled.system().multibody_component());
    plan.CalcAppliedForcesAndObservations(view.context(), *workspace,
                                          context.wheel_rail_projection_station_hints_meters(),
                                          context.nominal_rail_offsets_meters(),
                                          wrenches, observations);
    return observations;
}

Eigen::VectorXd Derivatives(const AssembledVehicleSystem& system, SystemRuntimeContext& context) {
    Eigen::VectorXd result(system.system().continuous_state_size());
    system.compiled_plan().CalcStateTimeDerivatives(context, result);
    return result;
}

void VerifyCheckedStartup(const VehicleProject& project, const std::filesystem::path& data_root) {
    using vehicle_project_editing::VehicleProjectEditingSession;
    auto carrier_in_world = project;
    carrier_in_world.initial_state.reference_frame = vehicle_project::InitialStateReferenceFrame::kWorld;
    VehicleProjectEditingSession wrong_frame(std::move(carrier_in_world), data_root);
    const auto report = wrong_frame.CheckMechanics();
    const auto& carrier = project.contact_record->definition.declaration.carriers.front();
    const vehicle_project::ElementReference carrier_body{vehicle_project::ElementKind::kRigidBody,
                                                          carrier.body_name};
    Require(report.refusals.size() == 1 &&
                report.refusals.front().subject == vehicle_project_editing::PropertySubject{carrier_body} &&
                report.refusals.front().reason.contains("$.model.initial_state.reference_frame"),
            "world coordinates for a contact carrier must not be interpreted as track coordinates");

    auto no_line = project;
    no_line.track.reset();
    no_line.initial_state.reference_frame = vehicle_project::InitialStateReferenceFrame::kWorld;
    try {
        (void)vehicle_project::AssembleVehicleProject(no_line, nullptr);
        throw std::runtime_error("run assembly accepted wheel-rail contact without a line");
    } catch (const std::invalid_argument& refusal) {
        Require(std::string_view(refusal.what()).contains("$.run.track"), refusal.what());
    }
    VehicleProjectEditingSession world(std::move(no_line), data_root);
    const auto world_report = world.CheckMechanics();
    Require(
        world_report.refusals.size() == 1 &&
            world_report.refusals.front().reason.contains("$.run.track is null") &&
            !world_report.refusals.front().subject &&
            !world_report.refusals.front().property_name && world.preview() &&
            world.preview()->project_revision == world.revision() &&
            world.preview()->rigid_bodies.size() ==
                project.vehicle_definition.rigid_bodies.size() &&
            !world.checked_assembly(),
        "contact in world coordinates must refuse start-up and still draw the mechanical model");

    const vehicle_project::ElementReference body_without_line{
        vehicle_project::ElementKind::kRigidBody,
        project.initial_state.free_bodies.front().body_name};
    Require(world.SetSubjectProperty(body_without_line, "mass_kilograms", 0.).has_value(),
            "invalid mass could not be entered in the draft");
    const auto incomplete = world.CheckMechanics();
    Require(incomplete.refusals.size() == 2 &&
                incomplete.refusals[0].subject ==
                    vehicle_project_editing::PropertySubject{body_without_line} &&
                incomplete.refusals[1].reason.contains("$.run.track"),
            "a missing line suppressed the mechanical check");

    auto stopped = project;
    auto& bodies = stopped.initial_state.free_bodies;
    auto body = std::ranges::find(bodies, carrier.body_name,
                                  &vehicle_project::FreeBodyInitialState::body_name);
    body->body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second.x() = 0;
    const vehicle_project::ElementReference stopped_body{vehicle_project::ElementKind::kRigidBody,
                                                         body->body_name};
    VehicleProjectEditingSession stalled(std::move(stopped), data_root);
    const auto speed = stalled.CheckMechanics();
    Require(speed.refusals.size() == 1 &&
                speed.refusals.front().reason.contains("positive initial longitudinal velocity") &&
                speed.refusals.front().subject ==
                    vehicle_project_editing::PropertySubject{stopped_body} &&
                speed.refusals.front().property_name ==
                    "initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_"
                    "meters_per_second" &&
                !stalled.checked_assembly(),
            "carrier-speed refusal did not locate the body's initial velocity");

    using vehicle_project_editing::ProjectSettings;
    const auto require_refusal = [&](VehicleProject draft,
                                     vehicle_project_editing::PropertySubject subject,
                                     std::string_view property, std::string_view reason) {
        VehicleProjectEditingSession session(std::move(draft), data_root);
        const auto report = session.CheckMechanics();
        Require(report.refusals.size() == 1 && report.refusals.front().subject == subject &&
                    report.refusals.front().property_name == property &&
                    report.refusals.front().reason.contains(reason) && !session.checked_assembly(),
                "start-up refusal did not locate " + std::string(property) +
                    (report.refusals.empty() ? "" : ": " + report.refusals.front().reason));
    };
    auto draft = project;
    draft.initial_state.load_condition_identifier.clear();
    require_refusal(draft, ProjectSettings::kInitialConditions, "load_condition_identifier",
                    "non-empty logical identity");
    draft = project;
    draft.contact_record->definition.wheel.profile = draft.track->cross_section.rail_profile;
    require_refusal(draft, ProjectSettings::kWheel, "profile.profile_identifier", "rail profile role");
    draft = project;
    auto& rail = draft.track->cross_section.rail_profile;
    const std::string invalid_identifier = "rail with spaces";
    rail = wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        rail.role(), invalid_identifier, std::move(rail).authored_lateral_meters(),
        std::move(rail).authored_vertical_meters());
    require_refusal(draft, ProjectSettings::kTrackCrossSection, "rail_profile.profile_identifier",
                    "outside [A-Za-z0-9._-]");
    draft = project;
    auto& support = draft.initial_state.contact_carriers.back();
    support.right_support_force_newtons = 0.0;
    require_refusal(draft,
                    vehicle_project::ElementReference{vehicle_project::ElementKind::kContactCarrier,
                                                      support.carrier_name},
                    "initial_state.right_support_force_newtons",
                    "target wheel load must be greater than 0");
    draft = project;
    auto& station = draft.initial_state.free_bodies.front();
    station.position_meters.x() = std::numeric_limits<double>::infinity();
    require_refusal(draft,
                    vehicle_project::ElementReference{vehicle_project::ElementKind::kRigidBody,
                                                      station.body_name},
                    "initial_state.position_meters", "must be finite");
    const vehicle_project::ElementReference unplaced{vehicle_project::ElementKind::kRigidBody,
                                                     station.body_name};
    draft.gravitational_acceleration_meters_per_second_squared.reset();
    VehicleProjectEditingSession two_errors(std::move(draft), data_root);
    const auto both = two_errors.CheckMechanics().refusals;
    Require(both.size() == 2 &&
                both[0].subject == vehicle_project_editing::PropertySubject{unplaced} &&
                both[0].property_name == "initial_state.position_meters" &&
                both[0].reason.contains("must be finite") &&
                both[1].subject ==
                    vehicle_project_editing::PropertySubject{ProjectSettings::kGravity} &&
                both[1].property_name == "gravitational_acceleration_meters_per_second_squared" &&
                both[1].reason.contains("no gravitational acceleration") && two_errors.CheckMechanics().refusals == both,
            "the position and gravity refusals must both survive the check");

    VehicleProjectEditingSession imported(project, data_root);
    configuration::TrackIrregularityData upload{.identifier = "unsaved"};
    upload.channels[0] = {"lat", {298, 300, 302}, {0, 0.001, 0}};
    upload.channels[1] = {"vert", {298, 300, 302}, {0, -0.002, 0}};
    imported.ImportIrregularity(std::move(upload));
    const auto resolved = imported.ResolveIrregularityField();
    const auto result = imported.CheckMechanics();
    Require(result.refusals.empty(), result.refusals.empty() ? "" : result.refusals.front().reason);
    const auto snapshot = imported.checked_assembly();
    auto run = snapshot->CreateRunContext(imported.project().simulation.core_count);
    CompareMechanicalState(*run, snapshot->initial_context());
    Require(std::ranges::equal(
                run->wheel_rail_projection_station_hints_meters(),
                snapshot->initial_context().wheel_rail_projection_station_hints_meters()),
            "a run lost the checked projection history");
    Eigen::VectorXd state(snapshot->vehicle_system().system().continuous_state_size());
    snapshot->vehicle_system().system().CopyContinuousState(*run, state);
    snapshot->vehicle_system().system().SetTimeAndContinuousState(*run, 0.25, state);
    Require(snapshot->initial_context().time_seconds() == 0.0,
            "a run changed the checked snapshot");
    const auto* field = snapshot->vehicle_system().wheel_rail_contact_force_plan()->track_irregularity_field();
    Require(field == resolved.get() && field->LateralDisplacementMeters(300) == 0.001 &&
                field->VerticalDisplacementMeters(300) == -0.002,
            "the initialized contact plan did not use the unsaved samples");
    Require(imported.CheckMechanics().refusals.empty() && imported.checked_assembly() == snapshot,
            "an unchanged checked import was reassembled");
    const auto first_count = run->core_count();
    const auto changed = imported.SetSubjectProperty(
        ProjectSettings::kSimulationSettings, "core_count",
        vehicle_project_editing::PropertyText{"3"});
    Require(changed && imported.CheckMechanics().refusals.empty() &&
                imported.checked_assembly() == snapshot,
            "a core-count edit rebuilt the mechanical assembly");
    auto next = snapshot->CreateRunContext(imported.project().simulation.core_count);
    Require(next->core_count() == std::min(3, omp_get_num_procs()) &&
                first_count == 1 && run->core_count() == first_count,
            "only the next run should take the edited core count");
    imported.SelectLibraryIrregularity(std::nullopt);
    Require(!imported.checked_assembly() && field->LateralDisplacementMeters(300) == 0.001,
            "editing the session changed the retained assembly");
}

void VerifyContact(const std::filesystem::path& root, const char* vehicle_name,
                   vehicle_project::ProjectTrack track, int torque_count) {
    const auto files = root / "vehicle_library" / vehicle_name;
    const auto vehicle =
        configuration::LoadVehicleDefinitionFromJsonFile(files / "vehicle_definition.json");
    auto startup = configuration::LoadResolvedStartupStateFromJsonFile(
        files / "startup_states/moving_startup_60kmh.json");
    const auto departure_startup = startup;
    // On the curve, the leading wheels where AAR5 fades in. Further in, its rails lie
    // millimetres off, beyond the 2 mm a run may shift them by.
    for (auto& body : startup.free_body_startup_states)
        body.track_station_meters += 155;
    const auto contact =
        configuration::LoadVehicleContactRecordFromJsonFile(files / "contact_record.json", root);
    auto project = vehicle_project::MakeVehicleProject(vehicle, testing::kSimulationSettingsExample,
                                                       contact);
    const std::string dataset = "aar5_irregularity";
    track.irregularity = vehicle_project::LibraryIrregularity{dataset};
    project.track = track;
    vehicle_project::ImportInitialState(project, startup);
    const auto field = vehicle_project::ResolveProjectIrregularity(track.irregularity, root, {});
    auto actual = vehicle_project::AssembleVehicleProject(project, field);
    Require(configuration::DescribeIntegrationStates(vehicle) ==
                configuration::DescribeIntegrationStates(actual.vehicle_system().system()),
            "declared state families must match the assembled vehicle");
    VerifyCheckedStartup(project, root);
    auto& project_context = actual.initial_context();
    const auto observations = ContactObservations(actual.vehicle_system(), project_context);
    Require(observations.size() == project.contact_record->definition.declaration.interfaces.size() &&
                std::ranges::any_of(observations, [](const auto& interface) {
                    return interface.contact_patch_count > 0;
                }),
            "vehicle has missing interfaces or no loaded contact patch");

    // Compare the project with the same library mechanics at zero applied torque.
    const auto compare_records = [&](vehicle_project::AssembledVehicleProject& passive,
                                     const configuration::ResolvedStartupState& source,
                                     std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> field) {
        const auto input = test::ContactAssemblyInput(
            vehicle, source, contact, {track.geometry, track.cross_section, std::move(field)});
        auto reference = configuration::AssembleMechanicalSystem(input);
        auto& context = *reference.initial_context;
        const auto& torques = context.held_inputs().torques_newton_metres;
        Require(passive.vehicle_system().system().held_active_torque_count() == torque_count &&
                    torques.size() == torque_count && torques.isZero(0.0),
                "unexpected initial wheel torque channels");
        CompareMechanicalState(passive.initial_context(), context);
        RequireSameBits(Derivatives(passive.vehicle_system(), passive.initial_context()),
                        Derivatives(*reference.vehicle_system, context), "initial RHS");
        const auto expected = ContactObservations(*reference.vehicle_system, context);
        const auto actual = ContactObservations(passive.vehicle_system(), passive.initial_context());
        Require(expected.size() == actual.size(), "contact interface count");
        for (std::size_t i = 0; i < expected.size(); ++i) {
            Require(expected[i].contact_patch_count == actual[i].contact_patch_count, "patch count");
            for (std::size_t j = 0; j < expected[i].contact_patch_count; ++j) {
                using Patch = forces::WheelRailContactPatchObservation;
                for (auto force : {&Patch::normal_force_newtons,
                                   &Patch::longitudinal_force_on_wheel_in_contact_frame_newtons,
                                   &Patch::lateral_force_on_wheel_in_contact_frame_newtons}) {
                    Require(std::bit_cast<std::uint64_t>(expected[i].patches[j].*force) ==
                                std::bit_cast<std::uint64_t>(actual[i].patches[j].*force),
                            "project and library-record contact force differs at " +
                                std::string(reference.vehicle_system->wheel_rail_contact_force_plan()->interface_name(i)));
                }
            }
        }
    };
    compare_records(actual, startup, field);
    auto departure = project;
    vehicle_project::ImportInitialState(departure, departure_startup);
    for (const auto& source : {track.irregularity, vehicle_project::ProjectIrregularity{}}) {
        departure.track->irregularity = source;
        auto departure_field = vehicle_project::ResolveProjectIrregularity(source, root, {});
        auto passive = vehicle_project::AssembleVehicleProject(departure, departure_field);
        compare_records(passive, departure_startup, std::move(departure_field));
    }
    project.contact_record.reset();
    project.initial_state.contact_carriers.clear();
    const auto without_contact = vehicle_project::AssembleVehicleProject(project, field);
    CompareMechanicalState(without_contact.initial_context(), project_context);
    const auto line = configuration::BuildTrackGeometry(track.geometry);
    project.gravitational_acceleration_meters_per_second_squared.reset();
    const auto from_temporary =
        vehicle_project::PlaceProjectInitialState(VehicleProject(project), &line);
    const auto owned_context =
        from_temporary.mechanical.MakeInitialRuntimeContext(without_contact.vehicle_system());
    CompareMechanicalState(*owned_context, project_context);
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2)
        return 2;
    try {
        const std::filesystem::path root(argv[1]);
        const auto tracks = root / "track_library";
        const vehicle_project::ProjectTrack track{
            configuration::LoadTrackGeometryRecordFromJsonFile(
                tracks / "geometries/r300_centerline_superelevation_1100m.json"),
            configuration::LoadTrackCrossSectionFromJsonFile(tracks /
                                                             "cross_sections/standard_gauge.json"),
            {}};
        VerifyFreeFall(
            vehicle_project::ReadVehicleProjectFile(
                {root / "apps/vehicle_modeling_web/project_templates", "single_body"}),
            track, root);
        VerifyContact(root, "gz18", track, 0);
        VerifyContact(root, "irw", track, 8);
    } catch (const std::exception& failure) {
        std::fprintf(stderr, "%s\n", failure.what());
        return 1;
    }
}
