#include <algorithm>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "orvd/configuration/load_profile_points.h"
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
    const Eigen::Vector3d position(2.0, 0.4, -1.2), velocity(-2.0, 3.0, 0.5);
    body.position_meters = position;
    body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second = velocity;
    body.rotation_reference_from_body = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d angular(0.2, -0.3, 0.7);
    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second = angular;
    auto world = vehicle_project::AssembleVehicleProject(project, data_root, nullptr);
    auto& context = world.initial_context();
    Require(world.vehicle_system().contact_force_plan() == nullptr &&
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

    const auto line = configuration::BuildTrackGeometry(track.geometry);
    const auto require_frame_mismatch = [&](const track_geometry::TrackGeometry* compiled) {
        try {
            (void)vehicle_project::PlaceProjectInitialState(project, compiled);
        } catch (const std::invalid_argument& error) {
            Require(std::string_view(error.what()).contains("reference frame"), error.what());
            return;
        }
        throw std::runtime_error("placement accepted a line inconsistent with the project");
    };
    require_frame_mismatch(&line);
    project.track = track;
    require_frame_mismatch(nullptr);
    const auto tracked = vehicle_project::AssembleVehicleProject(
        project, data_root,
        vehicle_project::ResolveProjectIrregularity(track.irregularity, data_root, {}));
    const auto frame =
        configuration::BuildTrackGeometry(track.geometry)
            .EvaluateTrackFrame(track.vehicle_layout_reference_track_station_meters + position.x())
            .pose();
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
    Require(tracked.vehicle_system().contact_force_plan() == nullptr, "free fall gained contact");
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
    const auto& plan = *assembled.contact_force_plan();
    auto workspace = plan.CreateWorkspace();
    std::vector<multibody_model::AppliedBodyWrench> wrenches(plan.body_wrench_count());
    std::vector<forces::WheelRailContactInterfaceObservation> observations(plan.interface_count());
    const auto view = assembled.system().GetMultibodyComponentView(
        context, assembled.system().multibody_component());
    plan.CalcAppliedForcesAndObservations(view.context(), *workspace,
                                          context.wheel_rail_projection_station_hints_meters(),
                                          wrenches, observations);
    return observations;
}

Eigen::VectorXd Derivatives(const AssembledVehicleSystem& system, SystemRuntimeContext& context) {
    Eigen::VectorXd result(system.system().continuous_state_size());
    system.compiled_plan().CalcStateTimeDerivatives(context, result);
    return result;
}

void VerifyCheckedStartup(const VehicleProject& project, const std::filesystem::path& data_root,
                          const std::filesystem::path& scratch_root) {
    using vehicle_project_editing::VehicleProjectEditingSession;
    auto no_line = project;
    no_line.track.reset();
    try {
        (void)vehicle_project::AssembleVehicleProject(no_line, data_root, nullptr);
        throw std::runtime_error("run assembly accepted wheel-rail contact without a line");
    } catch (const std::invalid_argument& refusal) {
        Require(std::string_view(refusal.what()).contains("$.track"), refusal.what());
    }
    VehicleProjectEditingSession world(std::move(no_line), data_root);
    const auto world_report = world.CheckMechanics();
    Require(
        world_report.refusals.size() == 1 &&
            world_report.refusals.front().reason.contains("cannot run without a line at $.track") &&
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
                incomplete.refusals[1].reason.contains("$.track"),
            "a missing line suppressed the mechanical check");

    auto stopped = project;
    const auto& carrier = stopped.contact_record->definition.declaration.carriers.front();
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
                    "is empty");
    draft = project;
    draft.track->irregularity = std::monostate{};
    const auto profile_path = draft.contact_record->definition.wheel.profile.profile_path;
    const auto restored_profile = scratch_root / profile_path;
    std::filesystem::create_directories(restored_profile.parent_path());
    std::filesystem::remove(restored_profile);
    VehicleProjectEditingSession repaired(std::move(draft), scratch_root);
    const auto missing_file = repaired.CheckMechanics();
    Require(missing_file.refusals.size() == 1 &&
                missing_file.refusals.front().subject ==
                    vehicle_project_editing::PropertySubject{ProjectSettings::kWheel} &&
                missing_file.refusals.front().property_name == "profile.profile_path" &&
                missing_file.refusals.front().reason.contains(profile_path.string()) &&
                !repaired.checked_assembly(),
            "a missing wheel profile did not locate the file");
    std::filesystem::copy_file(data_root / profile_path, restored_profile);
    Require(repaired.CheckMechanics().refusals.empty() && repaired.checked_assembly(),
            "repairing the wheel profile did not clear the start-up refusal");
    const auto original_snapshot = repaired.checked_assembly();
    auto profile = configuration::LoadProfilePointsFromJsonFile(restored_profile);
    auto lateral = std::move(profile).authored_lateral_meters();
    auto vertical = std::move(profile).authored_vertical_meters();
    for (double& height : vertical)
        height += 0.0001;
    configuration::WriteProfilePointsToJsonFile(
        restored_profile,
        wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
            profile.role(), profile.identifier(), std::move(lateral), std::move(vertical)));
    Require(repaired.CheckMechanics().refusals.empty() && repaired.checked_assembly() &&
                repaired.checked_assembly() != original_snapshot,
            "a changed wheel profile did not replace the checked assembly");
    std::filesystem::remove(restored_profile);
    Require(
        repaired.CheckMechanics().refusals == missing_file.refusals && !repaired.checked_assembly(),
        "a removed wheel profile left a successful check cached");
    draft = project;
    draft.contact_record->definition.wheel.profile.profile_identifier = "different_profile";
    require_refusal(draft, ProjectSettings::kWheel, "profile.profile_identifier",
                    "different_profile");
    draft = project;
    auto& rail = draft.track->cross_section.rail_profile;
    const std::string invalid_identifier = "rail with spaces";
    rail = wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        rail.role(), invalid_identifier, std::move(rail).authored_lateral_meters(),
        std::move(rail).authored_vertical_meters());
    draft.contact_record->rail_profile_vertical_datum.rail_profile_identifier = invalid_identifier;
    require_refusal(draft, ProjectSettings::kInitialConditions, "rail_profile_identifier",
                    "wheel_rail_binding.rail_profile_identifier");
    draft = project;
    auto& support = draft.initial_state.contact_carriers.back();
    support.right_support_force_newtons = 0.0;
    require_refusal(draft,
                    vehicle_project::ElementReference{vehicle_project::ElementKind::kContactCarrier,
                                                      support.carrier_name},
                    "initial_state.right_support_force_newtons", "not strictly positive");
    draft = project;
    auto& station = draft.initial_state.free_bodies.front();
    const double largest = std::numeric_limits<double>::max();
    station.position_meters.x() = largest;
    draft.track->vehicle_layout_reference_track_station_meters = largest;
    require_refusal(draft,
                    vehicle_project::ElementReference{vehicle_project::ElementKind::kRigidBody,
                                                      station.body_name},
                    "initial_state.position_meters", "not finite");
    const vehicle_project::ElementReference unplaced{vehicle_project::ElementKind::kRigidBody,
                                                     station.body_name};
    draft.initial_state.load_condition_identifier.clear();
    VehicleProjectEditingSession two_errors(std::move(draft), data_root);
    const auto both = two_errors.CheckMechanics().refusals;
    Require(both.size() == 2 &&
                both[0].subject == vehicle_project_editing::PropertySubject{unplaced} &&
                both[0].property_name == "initial_state.position_meters" &&
                both[0].reason.contains("not finite") &&
                both[1].subject ==
                    vehicle_project_editing::PropertySubject{ProjectSettings::kInitialConditions} &&
                both[1].property_name == "load_condition_identifier" &&
                both[1].reason.contains("is empty") && two_errors.CheckMechanics().refusals == both,
            "the preview and start-up refusals must both survive the check");

    VehicleProjectEditingSession library(project, data_root);
    Require(library.CheckMechanics().refusals.empty(), "library source did not assemble");
    const auto library_snapshot = library.checked_assembly();
    Require(
        library.CheckMechanics().refusals.empty() && library.checked_assembly() == library_snapshot,
        "unchanged library samples caused a second contact assembly");

    VehicleProjectEditingSession imported(project, data_root);
    configuration::TrackIrregularityData upload{.identifier = "unsaved"};
    upload.channels[0] = {"lat", {298, 300, 302}, {0, 0.001, 0}};
    upload.channels[1] = {"vert", {298, 300, 302}, {0, -0.002, 0}};
    imported.ImportIrregularity(std::move(upload));
    const auto resolved = imported.ResolveIrregularityField();
    const auto result = imported.CheckMechanics();
    Require(result.refusals.empty(), result.refusals.empty() ? "" : result.refusals.front().reason);
    const auto snapshot = imported.checked_assembly();
    auto run = snapshot->CreateRunContext();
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
    const auto* field = snapshot->vehicle_system().contact_force_plan()->track_irregularity_field();
    Require(field == resolved.get() && field->LateralDisplacementMeters(300) == 0.001 &&
                field->VerticalDisplacementMeters(300) == -0.002,
            "the initialized contact plan did not use the unsaved samples");
    Require(imported.CheckMechanics().refusals.empty() && imported.checked_assembly() == snapshot,
            "an unchanged checked import was reassembled");
    imported.SelectLibraryIrregularity(std::nullopt);
    Require(!imported.checked_assembly() && field->LateralDisplacementMeters(300) == 0.001,
            "editing the session changed the retained assembly");
}

void VerifyContact(const std::filesystem::path& root, const std::filesystem::path& scratch,
                   const char* vehicle_name, vehicle_project::ProjectTrack track,
                   int runner_torque_channels, const auto assemble_runner) {
    const auto files = root / "vehicle_library" / vehicle_name;
    const auto vehicle =
        configuration::LoadVehicleDefinitionFromJsonFile(files / "vehicle_definition.json");
    const auto startup = configuration::LoadResolvedStartupStateFromJsonFile(
        files / "startup_states/moving_startup_60kmh.json");
    auto project = vehicle_project::MakeVehicleProject(
        vehicle, testing::kSimulationSettingsExample,
        configuration::LoadVehicleContactRecordFromJsonFile(files / "contact_record.json"));
    const std::string dataset = "aar5_irregularity";
    track.irregularity = vehicle_project::LibraryIrregularity{dataset};
    project.track = track;
    vehicle_project::ImportInitialState(project, startup);
    const auto field = vehicle_project::ResolveProjectIrregularity(track.irregularity, root, {});
    const auto require_field_mismatch = [&](const VehicleProject& draft, const auto& supplied) {
        try {
            (void)vehicle_project::AssembleVehicleProject(draft, root, supplied);
        } catch (const std::invalid_argument& refusal) {
            Require(std::string_view(refusal.what()).contains("$.track.irregularity"),
                    refusal.what());
            return;
        }
        throw std::runtime_error(
            "assembly accepted an irregularity field inconsistent with the project");
    };
    require_field_mismatch(project, nullptr);
    auto without_source = project;
    without_source.track->irregularity = std::monostate{};
    require_field_mismatch(without_source, field);
    auto actual = vehicle_project::AssembleVehicleProject(project, root, field);
    VerifyCheckedStartup(project, root, scratch / vehicle_name);
    const auto runner =
        assemble_runner(vehicle, startup, configuration::BuildTrackGeometry(track.geometry), root,
                        track.cross_section, track.vehicle_layout_reference_track_station_meters,
                        std::make_unique<wheel_rail_contact::TrackIrregularityField>(
                            configuration::LoadTrackIrregularityFieldFromDataRoot(root, dataset)));
    // Compare the project and qualification entry points at their initial contexts.
    const auto& reference = runner->vehicle_system();
    auto& runner_context = runner->initial_context().context();
    auto& project_context = actual.initial_context();
    CompareMechanicalState(project_context, runner_context);
    const auto compare_initial_rhs = [&](auto& passive, const auto& qualification) {
        auto& source = qualification.initial_context().context();
        const auto& torques = source.held_independent_wheel_active_torques_newton_metres();
        Require(passive.vehicle_system().system().held_active_torque_count() == 0 &&
                    torques.size() == runner_torque_channels && torques.isZero(0.0),
                "expected passive project and zero held wheel torques in the reference");
        RequireSameBits(Derivatives(passive.vehicle_system(), passive.initial_context()),
                        Derivatives(qualification.vehicle_system(), source),
                        "initial RHS");
    };
    compare_initial_rhs(actual, *runner);
    const auto expected = ContactObservations(reference, runner_context);
    const auto observations = ContactObservations(actual.vehicle_system(), project_context);
    Require(observations.size() == expected.size(), "contact interface count");
    std::size_t patch_count = 0;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const auto& interface = observations[i];
        Require(interface.contact_patch_count == expected[i].contact_patch_count, "patch count");
        patch_count += interface.contact_patch_count;
        for (std::size_t patch = 0; patch < interface.contact_patch_count; ++patch) {
            using Patch = forces::WheelRailContactPatchObservation;
            for (auto force : {&Patch::normal_force_newtons,
                               &Patch::longitudinal_force_on_wheel_in_contact_frame_newtons,
                               &Patch::lateral_force_on_wheel_in_contact_frame_newtons}) {
                Require(std::bit_cast<std::uint64_t>(interface.patches[patch].*force) ==
                            std::bit_cast<std::uint64_t>(expected[i].patches[patch].*force),
                        "patch force at " +
                            std::string(reference.contact_force_plan()->interface_name(i)));
            }
        }
    }
    Require(patch_count > 0, "vehicle had no loaded contact patch");
    // Both passive departures use layout station zero, with and without track irregularity.
    for (auto departure : {project, without_source}) {
        departure.track->vehicle_layout_reference_track_station_meters = 0.0;
        const auto departure_field =
            vehicle_project::ResolveProjectIrregularity(departure.track->irregularity, root, {});
        auto passive = vehicle_project::AssembleVehicleProject(departure, root, departure_field);
        auto runner_field = departure_field
            ? std::make_unique<wheel_rail_contact::TrackIrregularityField>(
                  configuration::LoadTrackIrregularityFieldFromDataRoot(root, dataset))
            : nullptr;
        auto departure_runner = assemble_runner(
            vehicle, startup, configuration::BuildTrackGeometry(track.geometry), root,
            track.cross_section, 0.0, std::move(runner_field));
        compare_initial_rhs(passive, *departure_runner);
    }
    project.contact_record.reset();
    project.initial_state.contact_carriers.clear();
    const auto without_contact = vehicle_project::AssembleVehicleProject(project, root, field);
    CompareMechanicalState(without_contact.initial_context(), runner_context);
    const auto line = configuration::BuildTrackGeometry(track.geometry);
    const auto from_temporary =
        vehicle_project::PlaceProjectInitialState(VehicleProject(project), &line);
    const auto owned_context =
        from_temporary.mechanical.MakeInitialRuntimeContext(without_contact.vehicle_system());
    CompareMechanicalState(*owned_context, runner_context);
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 3)
        return 2;
    try {
        const std::filesystem::path root(argv[1]);
        const auto tracks = root / "track_library";
        const vehicle_project::ProjectTrack track{
            configuration::LoadTrackGeometryRecordFromJsonFile(
                tracks / "geometries/r300_centerline_superelevation_1100m.json"),
            configuration::LoadTrackCrossSectionFromJsonFile(tracks /
                                                             "cross_sections/standard_gauge.json"),
            300.0,
            {}};
        VerifyFreeFall(
            vehicle_project::ReadVehicleProjectFile(
                {root / "tools/vehicle_modeling_service/project_templates", "single_body"}),
            track, root);
        VerifyContact(root, argv[2], "gz18", track, 0, configuration::AssembleGz18ContactScenario);
        VerifyContact(root, argv[2], "irw", track, 8, configuration::AssembleIrwContactScenario);
    } catch (const std::exception& failure) {
        std::fprintf(stderr, "%s\n", failure.what());
        return 1;
    }
}
