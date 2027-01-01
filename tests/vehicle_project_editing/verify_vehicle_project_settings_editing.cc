#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/vehicle_project/assemble_vehicle_project.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"
#include "orvd/vehicle_project_editing/vehicle_project_editing_session.h"
#include "orvd/vehicle_project_editing/vehicle_project_preview.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_project/vehicle_project_comparison.h"
#include "vehicle_project_editing/vehicle_project_editing_verification.h"

// The project's settings edited as an element's properties are, on GZ18 and
// IRW. The settings use the contract's words, and no other
// word, the station layout's included, names settings. The gravity is read,
// set and undone, and set where the project stated none; a gravity the
// assembly refuses is the check's to report, not the edit's. The wheel's
// nominal rolling radius reaches the preview's wheels, the contact computation's profile
// origin mode takes each of its choices and nothing else, and a number that is
// not finite is refused. Exactly the properties the contract leaves read-only
// are refused, each by name; the wheel and the contact computation
// are refused while there is no contact record. A settings edit is one undo
// step and an unsaved change, and what it wrote is read back after saving and
// reopening.

namespace {

using namespace orvd;
using editing_verification::Fail;
using editing_verification::PlacedProjectWithContact;
using editing_verification::ReferenceVehicle;
using editing_verification::Require;
using vehicle_project::VehicleProject;
using vehicle_project::VehicleProjectFileLocation;
using vehicle_project_comparison::SameProject;
using vehicle_project_editing::ProjectSettings;
using vehicle_project_editing::PropertyReading;
using vehicle_project_editing::PropertySubject;
using vehicle_project_editing::PropertyText;
using vehicle_project_editing::PropertyToken;
using vehicle_project_editing::PropertyValue;
using vehicle_project_editing::PropertyValueKind;
using vehicle_project_editing::VehicleProjectEditingSession;

constexpr std::string_view kGravity = "gravitational_acceleration_meters_per_second_squared";

// The settings properties the contract makes editable, stated here
// independently of the library; every other settings property is read-only.
const std::set<std::pair<ProjectSettings, std::string>> kEditableSettingsProperties = {
    {ProjectSettings::kGravity, std::string(kGravity)},
    {ProjectSettings::kSimulationSettings, "duration_seconds"},
    {ProjectSettings::kSimulationSettings, "frame_period_seconds"},
    {ProjectSettings::kSimulationSettings, "core_count"},
    {ProjectSettings::kSimulationSettings, "method"},
    {ProjectSettings::kSimulationSettings, "jacobian_increment_rule"},
    {ProjectSettings::kSimulationSettings, "maximum_internal_steps_per_advance"},
    {ProjectSettings::kSimulationSettings, "relative_tolerance"},
    {ProjectSettings::kSimulationSettings, "generalized_position_absolute_tolerance"},
    {ProjectSettings::kSimulationSettings, "generalized_velocity_absolute_tolerance"},
    {ProjectSettings::kSimulationSettings, "series_force_absolute_tolerance_newtons"},
    {ProjectSettings::kTrackGeometry, "station_node_spacing_meters"},
    {ProjectSettings::kTrackGeometry, "superelevation_reference_baselength_meters"},
    {ProjectSettings::kInitialConditions, "load_condition_identifier"},
    {ProjectSettings::kWheel, "nominal_rolling_radius_meters"},
    {ProjectSettings::kWheel, "wheel_lateral_datum_magnitude_meters"},
    {ProjectSettings::kTrackCrossSection, "track_gauge_meters"},
    {ProjectSettings::kTrackCrossSection, "gauge_measuring_depth_meters"},
    {ProjectSettings::kTrackCrossSection, "rail_cant_radians"},
    {ProjectSettings::kSpectrumParameters, "station_grid.start_meters"},
    {ProjectSettings::kSpectrumParameters, "station_grid.end_meters"},
    {ProjectSettings::kSpectrumParameters, "station_grid.spacing_meters"},
    {ProjectSettings::kSpectrumParameters, "placement.start_meters"},
    {ProjectSettings::kSpectrumParameters, "placement.end_meters"},
    {ProjectSettings::kSpectrumParameters, "placement.fade_in_length_meters"},
    {ProjectSettings::kSpectrumParameters, "placement.fade_out_length_meters"},
    {ProjectSettings::kSpectrumParameters, "realization_seed"},
    {ProjectSettings::kContactComputation, "profile_origin_mode"},
};

std::string Describe(ProjectSettings settings) {
    return "the " + std::string(vehicle_project_editing::ProjectSettingsWord(settings)) +
           " settings";
}

PropertyReading ReadingOf(const VehicleProject& project, ProjectSettings settings,
                          std::string_view property_name) {
    const std::vector<PropertyReading> readings =
        vehicle_project_editing::ReadSubjectProperties(project, settings);
    const auto reading =
        std::ranges::find_if(readings, [property_name](const PropertyReading& candidate) {
            return candidate.description.name == property_name;
        });
    Require(reading != readings.end(),
            Describe(settings) + " have no property '" + std::string(property_name) + "'");
    return *reading;
}

double NumberOf(const VehicleProject& project, ProjectSettings settings,
                std::string_view property_name) {
    const PropertyReading reading = ReadingOf(project, settings, property_name);
    Require(reading.value.has_value() && std::holds_alternative<double>(*reading.value),
            Describe(settings) + " do not read '" + std::string(property_name) + "' as a number");
    return std::get<double>(*reading.value);
}

std::string TokenOf(const VehicleProject& project, ProjectSettings settings,
                    std::string_view property_name) {
    const PropertyReading reading = ReadingOf(project, settings, property_name);
    Require(reading.value.has_value() && std::holds_alternative<PropertyToken>(*reading.value),
            Describe(settings) + " do not read '" + std::string(property_name) + "' as a token");
    return std::get<PropertyToken>(*reading.value).token;
}

// `edit` must be refused, naming `settings` and `property_name`, leaving the
// session as it was.
template <typename Edit>
void RequireRefused(VehicleProjectEditingSession& session, ProjectSettings settings,
                    std::string_view property_name, Edit edit, std::string_view reason,
                    const std::string& what) {
    const VehicleProject before = session.project();
    const std::uint64_t revision = session.revision();
    const bool could_undo = session.can_undo();
    const auto outcome = edit();
    Require(!outcome.has_value(), what + " was accepted");
    Require(outcome.error().subject == PropertySubject{settings} &&
                outcome.error().property_name == std::string(property_name) &&
                outcome.error().reason.find(reason) != std::string::npos,
            what + " was refused without naming " + Describe(settings) + ", '" +
                std::string(property_name) + "' and why: " + outcome.error().reason);
    Require(SameProject(before, session.project()) && session.revision() == revision &&
                session.can_undo() == could_undo,
            what + " changed the session");
}

void VerifySimulationEditPreservesPreview(const ReferenceVehicle& reference,
                                         std::optional<track_irregularity::AarTrackClass> spectrum) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), ORVD_TEST_DATA_ROOT);
    if (spectrum)
        session.SelectIrregularitySpectrum(*spectrum);
    Require(session.CheckMechanics().refusals.empty() && !session.preview()->path_frames.empty(),
            "the reference line has no checked drawing");
    const auto* path_frames = session.preview()->path_frames.data();
    const auto require_preview = [&](bool passed) {
        Require(session.CheckMechanics().refusals.empty() == passed &&
                    session.preview()->project_revision == session.revision() &&
                    session.preview()->path_frames.data() == path_frames,
                "a simulation edit lost the current mechanical preview");
    };
    Require(session
                .SetSubjectProperty(ProjectSettings::kSimulationSettings, "duration_seconds",
                                    PropertyText{"-1"})
                .has_value(),
            "the negative duration draft was refused");
    require_preview(false);
    session.Undo();
    require_preview(true);
    session.Redo();
    require_preview(false);
}

void VerifySeriesForceSettings(const ReferenceVehicle& reference) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), ORVD_TEST_DATA_ROOT);
    const auto settings = ProjectSettings::kSimulationSettings;
    std::vector<vehicle_project::ElementReference> elements;
    for (const auto kind : {vehicle_project::ElementKind::kSeriesSpringViscousDamper,
                            vehicle_project::ElementKind::kPointToPointSeriesSpringBilinearDamper}) {
        const auto names = vehicle_project_editing::CollectElementNames(session.project(), kind);
        Require(!names.empty(), "the model must contain both kinds of series force element");
        for (const auto& name : names)
            elements.push_back({kind, name});
    }
    const auto check_fields = [&](std::size_t count, std::initializer_list<std::string_view> fields) {
        const auto readings = vehicle_project_editing::ReadSubjectProperties(session.project(), settings);
        std::vector<std::string_view> shown;
        for (const auto& reading : readings) {
            const auto name = reading.description.name;
            if (name != "series_force_absolute_tolerance_newtons" && !name.starts_with("newton.scales.series_force."))
                continue;
            Require(reading.description.section && reading.description.section->zh ==
                        "作用于全部 " + std::to_string(count) + " 个串联力元的内力状态",
                    "incorrect number of elements in the shared force settings");
            shown.push_back(name);
        }
        Require(std::ranges::equal(shown, fields), "unexpected series force settings");
    };
    check_fields(elements.size(), {"series_force_absolute_tolerance_newtons"});
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, "method", PropertyToken{"newmark"}),
                                          "select Newmark");
    const std::string correction = "newton.scales.series_force.correction";
    const std::string residual = "newton.scales.series_force.residual";
    const std::string reference_scale = "newton.scales.series_force.reference";
    const std::initializer_list<std::string_view> scales{correction, residual, reference_scale};
    check_fields(elements.size(), scales);
    for (const auto field : scales)
        Require(!ReadingOf(session.project(), settings, field).value, "unexpected series force preset");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, correction, 0.01),
                                          "set force correction scale");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, residual, 0.01),
                                          "set force residual scale");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, reference_scale, 0.0),
                                          "set a draft force scale");
    for (const auto& element : elements)
        editing_verification::RequireAccepted(session.RemoveSubject(element), "remove " + element.name);
    check_fields(0, {});
    editing_verification::RequireCheckPasses(session, "no remaining series force element");
    session.Undo();
    check_fields(1, scales);
    const auto refusals = session.CheckMechanics().refusals;
    Require(refusals.size() == 1 && refusals.front().subject == PropertySubject{settings} &&
                refusals.front().property_name == reference_scale,
            "restoring the force element did not locate the preserved invalid scale");
}

void VerifyTyreForceSettings(const std::filesystem::path& root) {
    const auto settings = ProjectSettings::kSimulationSettings;
    const std::string field = "tyre_lateral_force_absolute_tolerance_newtons";
    auto project = vehicle_project::EditableProject(vehicle_project::ReadProjectDocument(
        root / "vehicle_library/vtt/subsystem.json", root));
    project.gravitational_acceleration_meters_per_second_squared = 9.81;
    project.simulation = testing::kSimulationSettingsExample;
    VehicleProjectEditingSession session(std::move(project), root);

    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, "method", PropertyToken{"newmark"}),
                                          "select Newmark");
    const auto require_hidden = [&](std::string_view prefix) {
        const auto readings = vehicle_project_editing::ReadSubjectProperties(session.project(), settings);
        Require(std::ranges::none_of(readings, [&](const auto& reading) {
                    return reading.description.name.starts_with(prefix);
                }), "unexpected setting " + std::string(prefix));
    };
    require_hidden(field);
    require_hidden("newton.scales.series_force.");
    const std::string correction = "newton.scales.tyre_lateral_force.correction";
    const std::string residual = "newton.scales.tyre_lateral_force.residual";
    const std::string reference = "newton.scales.tyre_lateral_force.reference";
    for (const auto& name : {correction, residual, reference})
        Require(!ReadingOf(session.project(), settings, name).value, "unexpected tyre force preset");
    editing_verification::RequireCheckRefusal(session.CheckMechanics(), "positive", PropertySubject{settings}, correction);
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, correction, 1e-8), "set correction");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, residual, 1e-8), "set residual");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, reference, 3e4), "set reference");
    editing_verification::RequireCheckPasses(session, "Newmark with supplied tyre scales");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, reference, 0.0),
                                          "set a draft tyre scale");
    constexpr auto tyre = vehicle_project::ElementKind::kTyreRoadContact;
    for (const auto& name : vehicle_project_editing::CollectElementNames(session.project(), tyre))
        editing_verification::RequireAccepted(session.RemoveSubject(vehicle_project::ElementReference{tyre, name}),
                                              "remove " + name);
    require_hidden("newton.scales.tyre_lateral_force.");
    editing_verification::RequireCheckPasses(session, "no remaining tyres");
    session.Undo();
    editing_verification::RequireCheckRefusal(session.CheckMechanics(), "positive", PropertySubject{settings}, reference);
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, "method", PropertyToken{"zhai"}),
                                          "select Zhai");
    require_hidden("newton.");
    editing_verification::RequireCheckPasses(session, "Zhai with a tyre");
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, "method", PropertyToken{"cvode_bdf5"}),
                                          "return to ODE");
    Require(!ReadingOf(session.project(), settings, field).value,
            "returning to ODE must preserve an unset tyre tolerance");
    editing_verification::RequireCheckRefusal(session.CheckMechanics(), "positive", PropertySubject{settings}, field);
    editing_verification::RequireAccepted(session.SetSubjectProperty(settings, field, 1e-9),
                                          "set tyre lateral force tolerance");
    Require(NumberOf(session.project(), settings, field) == 1e-9, "tyre tolerance edit did not reach the settings");
    editing_verification::RequireCheckPasses(session, "ODE with the tyre tolerance supplied");
}

void VerifySubsystemForceSettings(const std::filesystem::path& root) {
    const auto car = vehicle_project::ReadProjectDocument(
        root / "tests/vehicle_project/subsystems/car.json", root);
    auto train = vehicle_project::ReadProjectDocument(
        root / "vehicle_library/gz18/consists/three_car.json", root);
    train.run = car.run;
    auto project = vehicle_project::EditableProject(std::move(train));
    const auto settings = ProjectSettings::kSimulationSettings;
    const std::string field = "series_force_absolute_tolerance_newtons";
    VehicleProjectEditingSession complete(project, root);
    editing_verification::RequireCheckPasses(complete, "three referenced cars");
    Require(ReadingOf(project, settings, field).description.section->zh ==
                "作用于全部 6 个串联力元的内力状态",
            "simulation settings missed the instances of a shared definition");
    editing_verification::RequireAccepted(complete.SetSubjectProperty(settings, field, 0.0),
                                          "set invalid series force tolerance");
    const auto report = complete.CheckMechanics();
    Require(report.refusals.size() == 1 && report.refusals.front().subject == PropertySubject{settings} &&
                report.refusals.front().property_name == field,
            "the check ignored series force states in child definitions");

    auto parent_force =
        car.model.vehicle_definition.force_elements.series_spring_viscous_dampers.front();
    parent_force.name = "buffer";
    parent_force.reference_frame_name = "car_1/rear_coupler_mount";
    parent_force.opposite_frame_name = "car_2/front_coupler_mount";
    project.vehicle_definition.force_elements.series_spring_viscous_dampers.push_back(
        std::move(parent_force));
    VehicleProjectEditingSession draft(std::move(project), root);
    Require(!draft.CheckMechanics().refusals.empty() && !draft.checked_assembly(),
            "a parent force without an initial state should be an unfinished draft");
    Require(ReadingOf(draft.project(), settings, field).description.section->zh ==
                "作用于全部 7 个串联力元的内力状态",
            "settings must count the parent force and child forces before the draft can start");
}

void VerifyNestedDraftInvariants(const std::filesystem::path& root) {
    using vehicle_project::ElementKind;
    auto document = vehicle_project::ReadProjectDocument(
        root / "apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json", root);
    auto local = document.model;
    auto& child = document.model.subsystems.emplace_back("sub", std::move(local)).model;
    auto& body = child.initial_state->free_bodies.front();
    const auto check = [&] {
        VehicleProjectEditingSession session(vehicle_project::EditableProject(document), root);
        return session.CheckMechanics();
    };
    body.rotation_reference_from_body = Eigen::Quaterniond(2, 0, 0, 0);
    editing_verification::RequireCheckRefusal(
        check(), "must be a unit quaternion",
        vehicle_project::ElementReference{ElementKind::kRigidBody, "sub/" + body.body_name},
        "initial_state.rotation_reference_from_body");
    body.rotation_reference_from_body.setIdentity();
    Require(check().refusals.empty(), "the corrected child orientation failed the check");

    child.element_groups = {{"parts", {{ElementKind::kRigidBody, "missing"}}}};
    const auto report = check();
    Require(report.refusals.size() == 1 && report.refusals.front().reason.contains("sub/element_groups") &&
                report.refusals.front().reason.contains("missing"),
            "a child group member did not identify its declaring instance");

    child.element_groups.clear();
    child.initial_state.reset();
    const auto missing = check();
    Require(missing.refusals.size() == 1 && missing.refusals.front().reason.contains("omits 'sub/body'"),
            "a missing child initial state did not identify its owner");
}

void VerifyGravity(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    const double stated = gz18.startup_state.gravitational_acceleration_meters_per_second_squared;
    const PropertyReading opened =
        ReadingOf(session.project(), ProjectSettings::kGravity, kGravity);
    Require(opened.description.value_kind == PropertyValueKind::kNumber &&
                opened.description.editable &&
                NumberOf(session.project(), ProjectSettings::kGravity, kGravity) == stated,
            "the gravity does not read as the start-up state's editable number");

    const auto set = session.SetSubjectProperty(ProjectSettings::kGravity, kGravity, 9.8);
    Require(set.has_value() && *set == PropertySubject{ProjectSettings::kGravity},
            "setting the gravity was refused or named another subject");
    Require(NumberOf(session.project(), ProjectSettings::kGravity, kGravity) == 9.8 &&
                session.project().gravitational_acceleration_meters_per_second_squared == 9.8 &&
                session.revision() == 1 && session.can_undo() && session.has_unsaved_changes(),
            "setting the gravity was not one edit with an unsaved change");
    session.Undo();
    Require(NumberOf(session.project(), ProjectSettings::kGravity, kGravity) == stated &&
                !session.can_undo() && !session.has_unsaved_changes(),
            "undoing the gravity edit did not bring the stated gravity back");

    // A gravity the assembly refuses is the check's to report.
    Require(session.CheckMechanics().refusals.empty(), "GZ18 did not pass the check");
    Require(session.SetSubjectProperty(ProjectSettings::kGravity, kGravity, -9.81).has_value(),
            "a negative gravity was refused by the edit, which must leave it to the check");
    Require(!session.CheckMechanics().refusals.empty(),
            "the check did not report a negative gravity");

    RequireRefused(
        session, ProjectSettings::kGravity, kGravity,
        [&session] {
            return session.SetSubjectProperty(ProjectSettings::kGravity, kGravity,
                                              std::numeric_limits<double>::quiet_NaN());
        },
        "finite", "a gravity that is not a number");

    // A project that states no gravity reads none, and takes one.
    VehicleProject without_gravity = PlacedProjectWithContact(gz18);
    without_gravity.gravitational_acceleration_meters_per_second_squared.reset();
    VehicleProjectEditingSession stating(without_gravity, ORVD_TEST_DATA_ROOT);
    const PropertyReading absent =
        ReadingOf(stating.project(), ProjectSettings::kGravity, kGravity);
    Require(!absent.value.has_value() && absent.description.editable,
            "a project stating no gravity does not read an absent, editable gravity");
    Require(stating.SetSubjectProperty(ProjectSettings::kGravity, kGravity, stated).has_value() &&
                stating.project().gravitational_acceleration_meters_per_second_squared == stated &&
                stating.CheckMechanics().refusals.empty(),
            "stating the gravity of a project that stated none did not let it pass the check");
}

void VerifyWheelRadiusReachesPreview(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    constexpr std::string_view kRadius = "nominal_rolling_radius_meters";
    const double radius = NumberOf(session.project(), ProjectSettings::kWheel, kRadius);
    Require(session.CheckMechanics().refusals.empty() && !session.preview()->wheels.empty() &&
                std::ranges::all_of(session.preview()->wheels,
                                    [radius](const auto& wheel) {
                                        return wheel.nominal_rolling_radius_meters == radius;
                                    }),
            "GZ18's wheels are not drawn at the wheel's nominal rolling radius");
    const double larger = radius * 1.1;
    Require(session.SetSubjectProperty(ProjectSettings::kWheel, kRadius, larger).has_value(),
            "setting the wheel's nominal rolling radius was refused");
    // With their centres where they were, the larger wheels reach some 40 mm into the rails, more
    // than SIMPACK's 2 mm of rail shift can carry, and a run is refused; the preview draws them.
    const auto refusals = session.CheckMechanics().refusals;
    Require(!refusals.empty() &&
                std::ranges::all_of(refusals,
                                    [](const auto& refusal) {
                                        return refusal.reason.contains("do not reach the target");
                                    }) &&
                std::ranges::all_of(session.preview()->wheels,
                                    [larger](const auto& wheel) {
                                        return wheel.nominal_rolling_radius_meters == larger;
                                    }),
            "the preview's wheels did not take the new nominal rolling radius");
    RequireRefused(
        session, ProjectSettings::kWheel, kRadius,
        [&session, kRadius] {
            return session.SetSubjectProperty(ProjectSettings::kWheel, kRadius,
                                              std::numeric_limits<double>::infinity());
        },
        "finite", "an infinite nominal rolling radius");
}

// Verify the placement and simplification of both displayed rail profiles.
void VerifyEditedGauge(const ReferenceVehicle& reference, const std::filesystem::path& data_root) {
    namespace contact = wheel_rail_contact;
    constexpr auto settings = ProjectSettings::kTrackCrossSection;
    constexpr double gauge = 1.5, depth = 0.018;
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), data_root);
    auto section = reference.track.cross_section;
    section.track_gauge_meters = 1.6;
    session.ReplaceTrackCrossSection(section);
    Require(session.project().track->cross_section == section, "cross section not replaced");
    session.Undo();
    Require(session.project().track->cross_section == reference.track.cross_section &&
                !session.can_undo(),
            "one undo did not restore the original section");
    Require(
        session.SetSubjectProperty(settings, "track_gauge_meters", gauge).has_value() &&
            session.SetSubjectProperty(settings, "gauge_measuring_depth_meters", depth).has_value(),
        "could not edit the gauge and its measuring depth");
    editing_verification::RequireCheckPasses(session, "edited cross section");
    section.track_gauge_meters = gauge;
    section.gauge_measuring_depth_meters = depth;
    Require(session.project().track->cross_section == section, "the gauge edits were lost");
    const auto& rails = session.preview()->swept_sections;
    const auto& contact_plan = *session.checked_assembly()->vehicle_system().wheel_rail_contact_force_plan();
    Require(rails.size() == 2, "the cross section must draw both rails");
    const auto check_rail = [&](const auto& points, contact::WheelSide side) {
        const auto& pose = contact_plan.pose_constants(side);
        Require(pose.rail_lateral_datum_meters == section.LayRail(side).datum.lateral_datum_meters,
                "the contact plan lost the edited gauge");
        const auto profile = section.rail_profile.ResolveForSide(side);
        const double c = std::cos(pose.rail_roll_radians), s = std::sin(pose.rail_roll_radians);
        const auto physical = [&](std::size_t i) -> Eigen::Vector2d {
            const auto y = profile.lateral_meters()[i], z = profile.vertical_meters()[i];
            return {pose.rail_lateral_datum_meters + c * y - s * z,
                    pose.rail_vertical_datum_meters + s * y + c * z};
        };
        Require(points.size() < profile.size(), "the drawing retained the full measured profile");
        std::size_t index = 0;
        for (const auto& end : points) {
            const Eigen::Vector2d from = physical(index), to{end[0], end[1]};
            const auto chord = (to - from).eval();
            while (index < profile.size() && (physical(index) - to).norm() > 1e-14) {
                const auto offset = (physical(index++) - from).eval();
                const double t = std::clamp(offset.dot(chord) / chord.squaredNorm(), 0.0, 1.0);
                Require((offset - t * chord).norm() <= 0.0001,
                        "drawn rail exceeds its physical profile tolerance");
            }
            Require(index < profile.size(), "a drawn rail point is absent from the solver profile");
        }
        Require(index + 1 == profile.size(),
                "drawn rail stops before the end of the solver profile");
        // Simplifying the measured polyline must retain both vertices of
        // each segment through the gauge plane. The actual gauge is set on
        // the continuous section, whose face can lie between those vertices.
        double crown = physical(0).y();
        for (std::size_t i = 1; i < profile.size(); ++i)
            crown = std::min(crown, physical(i).y());
        const auto drawn = [&](const Eigen::Vector2d& v) {
            return std::ranges::any_of(points, [&](const auto& p) {
                return (v - Eigen::Vector2d{p[0], p[1]}).norm() < 1e-14;
            });
        };
        for (std::size_t i = 1; i < profile.size(); ++i) {
            const auto a = physical(i - 1), b = physical(i);
            if ((a.y() < crown + depth) != (b.y() < crown + depth))
                Require(drawn(a) && drawn(b), "the drawing lost a gauge-plane segment");
        }
    };
    check_rail(rails[0], contact::WheelSide::kLeft);
    check_rail(rails[1], contact::WheelSide::kRight);
    for (const auto& [field, value] :
         {std::pair{"track_gauge_meters", 0.0}, std::pair{"gauge_measuring_depth_meters", 1.0}}) {
        Require(session.SetSubjectProperty(settings, field, value).has_value(),
                "draft edit refused");
        const auto report = session.CheckMechanics();
        Require(report.refusals.size() == 1 &&
                    report.refusals.front().subject == PropertySubject{settings} &&
                    report.refusals.front().property_name == field,
                "the check missed the offending cross-section property");
        session.Undo();
    }
}

void VerifyCrossSectionRules(const ReferenceVehicle& reference) {
    constexpr auto settings = ProjectSettings::kTrackCrossSection;
    const auto& original = reference.track.cross_section;
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), ORVD_TEST_DATA_ROOT);
    constexpr double cant = 0.05;
    Require(session.SetSubjectProperty(settings, "rail_cant_radians", cant).has_value() &&
                session.project().track->cross_section.pose_rail_cant_radians == cant &&
                session.project().track->cross_section.geometry_rail_cant_radians == cant,
            "a rail cant edit did not reach both consumers");
    session.Undo();
    Require(session.project().track->cross_section == original,
            "undo did not restore the two calibrated inputs");

    auto other = original;
    other.rail_profile = wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        wheel_rail_contact::ProfileRole::kRail, "other_rail", {-0.04, 0, 0.04}, {0.03, 0, 0.04});
    session.ReplaceTrackCrossSection(other);
    Require(vehicle_project::GenerateResolvedStartupState(session.project())
                    .wheel_rail_binding.rail_profile_identifier == other.rail_profile.identifier(),
            "a start-up record does not name the rail profile of the track");
    session.Undo();
    editing_verification::RequireCheckPasses(session, "restored cross section");
    VehicleProjectEditingSession no_contact(editing_verification::PlacedProject(reference),
                                            ORVD_TEST_DATA_ROOT);
    no_contact.ReplaceTrackCrossSection(other);
    editing_verification::RequireCheckPasses(no_contact, "track without wheel-rail settings");
    Require(!no_contact.preview()->path_frames.empty() &&
                no_contact.preview()->swept_sections.empty(),
            "a track without wheel-rail settings should draw only its centreline");

    other.rail_profile = wheel_rail_contact::ProfilePoints::FromAuthoredOrder(
        wheel_rail_contact::ProfileRole::kWheel, "wheel", {-0.04, 0, 0.04}, {0.03, 0, 0.04});
    no_contact.ReplaceTrackCrossSection(std::move(other));
    editing_verification::RequireCheckRefusal(no_contact.CheckMechanics(), "is a wheel profile",
                                             PropertySubject{settings},
                                             "rail_profile.profile_identifier");

    auto draft = session.project();
    draft.gravitational_acceleration_meters_per_second_squared.reset();
    draft.track->cross_section.track_gauge_meters = 0;
    const auto report =
        VehicleProjectEditingSession(std::move(draft), ORVD_TEST_DATA_ROOT).CheckMechanics();
    Require(report.refusals.size() == 2 &&
                std::ranges::any_of(report.refusals,
                                    [settings](const auto& refusal) {
                                        return refusal.subject == PropertySubject{settings} &&
                                               refusal.property_name == "track_gauge_meters";
                                    }) &&
                std::ranges::any_of(report.refusals,
                                    [](const auto& refusal) {
                                        return refusal.subject ==
                                               PropertySubject{ProjectSettings::kGravity};
                                    }),
            "the missing gravity hid the invalid gauge");
}

void VerifyRailOriginMode(const ReferenceVehicle& gz18) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    constexpr std::string_view kOriginMode = "profile_origin_mode";
    const PropertyReading reading =
        ReadingOf(session.project(), ProjectSettings::kContactComputation, kOriginMode);
    // The words the contact record file writes the origin modes as.
    const std::vector<std::string_view> modes = {"track_station", "profile_coordinate"};
    Require(reading.description.value_kind == PropertyValueKind::kToken &&
                std::ranges::equal(reading.description.choices, modes),
            "the rail's profile origin mode is not a token of the file's words");
    for (const std::string_view mode : modes) {
        Require(
            session.SetSubjectProperty(ProjectSettings::kContactComputation, kOriginMode,
                                       PropertyToken{std::string(mode)})
                    .has_value() &&
                TokenOf(session.project(), ProjectSettings::kContactComputation, kOriginMode) ==
                    mode,
            "setting the rail's profile origin mode to '" + std::string(mode) + "' did not take");
    }
    RequireRefused(
        session, ProjectSettings::kContactComputation, kOriginMode,
        [&session, kOriginMode] {
            return session.SetSubjectProperty(ProjectSettings::kContactComputation, kOriginMode,
                                              PropertyToken{"sideways"});
        },
        "'track_station', 'profile_coordinate'", "a profile origin mode that is none");
}

// The settings are the contract's five, in its order and under its words,
// stated here independently of the library; the word the station layout was
// written as names no settings, as an unknown word does not.
void VerifyLineRefusalLocations(const ReferenceVehicle& reference) {
    using configuration::ConstantScalarSegment;
    using configuration::HermiteCubicBlendSegment;
    using vehicle_project_editing::SequenceSubject;
    const auto project = PlacedProjectWithContact(reference);
    const auto check = [&](auto change, PropertySubject subject,
                           std::optional<std::string_view> property, std::string_view reason) {
        auto edited = project;
        change(edited.track->geometry);
        const auto report =
            VehicleProjectEditingSession(std::move(edited), ORVD_TEST_DATA_ROOT).CheckMechanics();
        Require(report.refusals.size() == 1, "expected one line refusal");
        const auto& refusal = report.refusals.front();
        Require(refusal.reason.find(reason) != std::string::npos && refusal.subject == subject &&
                    refusal.property_name == property,
                "wrong location for " + refusal.reason);
    };
    const auto settings = ProjectSettings::kTrackGeometry;
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    check([&](auto& g) { g.start_track_station_meters = nan; }, settings, std::nullopt,
          "the start track station must be finite");
    check([](auto& g) { g.station_node_spacing_meters = 0; }, settings,
          "station_node_spacing_meters", "station node spacing");
    check([](auto& g) { g.superelevation_reference_baselength_meters = 0; }, settings,
          "superelevation_reference_baselength_meters", "reference baselength");
    const SequenceSubject table{"curvature_profile", "segments"};
    check([](auto& g) { g.curvature_profile.segments.clear(); }, table, std::nullopt,
          "at least one segment");
    const SequenceSubject second{table.group, table.table, 1};
    const auto boundary = [&](configuration::TrackScalarSegmentRecord next,
                              std::string_view field) {
        check(
            [&](auto& g) {
                g.curvature_profile.segments = {ConstantScalarSegment{1000, 0.001}, next};
            },
            second, field, "no seam window");
    };
    boundary(ConstantScalarSegment{1000, 0}, "shape");
    boundary(ConstantScalarSegment{1000, -0.002}, "radius_meters");
    boundary(HermiteCubicBlendSegment{1000, 0, 0.001}, "start_side");
    boundary(HermiteCubicBlendSegment{1000, -0.002, 0}, "start_radius_meters");
    check([&](auto& g) { g.curvature_profile.segments = {HermiteCubicBlendSegment{2000, 0, nan}}; },
          SequenceSubject{table.group, table.table, 0}, "end_radius_meters", "end value");
}

void VerifySettingsWords() {
    const std::vector<std::pair<ProjectSettings, std::string_view>> settings_words = {
        {ProjectSettings::kGravity, "gravity"},
        {ProjectSettings::kVehicleIdentity, "vehicle_identity"},
        {ProjectSettings::kInitialConditions, "initial_conditions"},
        {ProjectSettings::kSimulationSettings, "simulation_settings"},
        {ProjectSettings::kWheel, "wheel"},
        {ProjectSettings::kContactComputation, "contact_computation"},
        {ProjectSettings::kTrackGeometry, "track_geometry"},
        {ProjectSettings::kTrackCrossSection, "track_cross_section"},
        {ProjectSettings::kIrregularity, "track_irregularity"},
        {ProjectSettings::kSpectrumParameters, "spectrum_parameters"},
        {ProjectSettings::kAlignment, "alignment"},
        {ProjectSettings::kLevel, "longitudinal_level"},
        {ProjectSettings::kGaugeNarrowing, "gauge_narrowing"},
        {ProjectSettings::kTrackRoll, "track_roll"}};
    Require(vehicle_project_editing::kProjectSettings.size() == settings_words.size(),
            "the number of settings differs from the protocol");
    for (std::size_t index = 0; index < settings_words.size(); ++index) {
        const auto& [settings, word] = settings_words[index];
        Require(vehicle_project_editing::kProjectSettings[index] == settings &&
                    vehicle_project_editing::ProjectSettingsWord(settings) == word &&
                    vehicle_project_editing::FindProjectSettingsWrittenAs(word) == settings,
                "the settings written as '" + std::string(word) +
                    "' are not the contract's, in its order");
    }
    for (const std::string_view word : {"station_layout", "colour"}) {
        Require(!vehicle_project_editing::FindProjectSettingsWrittenAs(word).has_value(),
                "the word '" + std::string(word) + "' names settings");
    }
}

// Exactly the properties the contract leaves read-only are refused, each by
// name; a count reads as a number and an enumeration as a token.
void VerifyReadOnlySettings(const ReferenceVehicle& reference) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(reference), ORVD_TEST_DATA_ROOT);
    session.SelectIrregularitySpectrum(orvd::track_irregularity::AarTrackClass::kAar5);
    std::set<std::pair<ProjectSettings, std::string>> editable;
    for (const ProjectSettings settings : vehicle_project_editing::kProjectSettings) {
        for (const PropertyReading& reading :
             vehicle_project_editing::ReadSubjectProperties(session.project(), settings)) {
            const std::string name(reading.description.name);
            const std::string what = Describe(settings) + " property '" + name + "'";
            Require(reading.description.value_kind != PropertyValueKind::kElementName,
                    what + " is described as an element's own name");
            if (reading.description.editable) {
                editable.emplace(settings, name);
                continue;
            }
            Require(reading.value.has_value(), what + " has no value");
            RequireRefused(
                session, settings, name,
                [&session, settings, &name, &reading] {
                    return session.SetSubjectProperty(settings, name, *reading.value);
                },
                "read-only", "writing " + what + " back");
        }
    }
    Require(editable == kEditableSettingsProperties,
            reference.definition.vehicle_name +
                ": the editable settings properties are not exactly the contract's");

    const PropertyReading count = ReadingOf(session.project(), ProjectSettings::kContactComputation,
                                            "tangential.longitudinal_cells");
    const PropertyReading rule = ReadingOf(session.project(), ProjectSettings::kContactComputation,
                                           "creep_coefficients_outside_table");
    const PropertyReading identity =
        ReadingOf(session.project(), ProjectSettings::kVehicleIdentity, "vehicle_name");
    Require(count.description.value_kind == PropertyValueKind::kNumber &&
                std::get<double>(*count.value) ==
                    static_cast<double>(
                        reference.contact_record.computation.tangential.longitudinal_cells) &&
                rule.description.value_kind == PropertyValueKind::kToken &&
                identity.description.value_kind == PropertyValueKind::kText &&
                std::get<PropertyText>(*identity.value).text == reference.definition.vehicle_name,
            reference.definition.vehicle_name +
                ": a count, an enumeration or a name reads as another kind");

    constexpr auto settings = ProjectSettings::kSimulationSettings;
    for (const std::string method : {"cvode_bdf2", "cvode_bdf5", "radau5", "newmark", "zhai"}) {
        if (TokenOf(session.project(), settings, "method") != method)
            editing_verification::RequireAccepted(session.SetSubjectProperty(settings, "method", PropertyToken{method}),
                                                  "select " + method);
        const auto readings = vehicle_project_editing::ReadSubjectProperties(session.project(), settings);
        const auto has = [&](std::string_view name) {
            return std::ranges::any_of(readings, [&](const auto& r) { return r.description.name == name; });
        };
        const bool fixed = method == "newmark" || method == "zhai";
        Require(has("maximum_internal_steps_per_advance") && has("relative_tolerance") == !fixed &&
                    has("jacobian_increment_rule") == method.starts_with("cvode_bdf") &&
                    has("step_size_seconds") == fixed && has("newton.maximum_iterations") == (method == "newmark"),
                "wrong integration settings shown for " + method);
    }
}

void VerifyContactSettingsNeedAContactRecord(const ReferenceVehicle& gz18) {
    VehicleProject without_contact = PlacedProjectWithContact(gz18);
    without_contact.contact_record.reset();
    VehicleProjectEditingSession session(without_contact, ORVD_TEST_DATA_ROOT);
    for (const ProjectSettings settings :
         {ProjectSettings::kWheel, ProjectSettings::kContactComputation}) {
        bool refused = false;
        try {
            (void)vehicle_project_editing::ReadSubjectProperties(session.project(), settings);
        } catch (const std::invalid_argument& error) {
            refused = std::string_view(error.what()).find("contact record") != std::string::npos;
        }
        Require(refused, "reading " + Describe(settings) +
                             " without a contact record was not refused for that reason");
        const std::string property_name(
            vehicle_project_editing::DescribeSettingsProperties(settings).front().name);
        RequireRefused(
            session, settings, property_name,
            [&session, settings, &property_name] {
                return session.SetSubjectProperty(settings, property_name, 1.0);
            },
            "contact record", "editing " + Describe(settings) + " without a contact record");
    }
    Require(!vehicle_project_editing::ReadSubjectProperties(session.project(),
                                                            ProjectSettings::kGravity)
                 .empty(),
            "the gravity cannot be read without a contact record");
}

void VerifySettingsSurviveSavingAndReopening(const ReferenceVehicle& gz18,
                                             const std::filesystem::path& directory) {
    VehicleProjectEditingSession session(PlacedProjectWithContact(gz18), ORVD_TEST_DATA_ROOT);
    Require(
        session.SetSubjectProperty(ProjectSettings::kGravity, kGravity, 9.8).has_value() &&
            session
                .SetSubjectProperty(ProjectSettings::kInitialConditions,
                                    "load_condition_identifier", PropertyText{"laden"})
                .has_value() &&
            session
                .SetSubjectProperty(ProjectSettings::kWheel, "nominal_rolling_radius_meters", 0.45)
                .has_value() &&
            session
                .SetSubjectProperty(ProjectSettings::kTrackCrossSection, "track_gauge_meters", 1.44)
                .has_value() &&
            session
                .SetSubjectProperty(ProjectSettings::kContactComputation, "profile_origin_mode",
                                    PropertyToken{"track_station"})
                .has_value(),
        "a settings edit was refused");
    const VehicleProjectFileLocation file{directory, "settings_probe"};
    session.SaveVehicleProjectAs(file);
    VehicleProjectEditingSession reopened(vehicle_project::ReadVehicleProjectFile(file), file,
                                          ORVD_TEST_DATA_ROOT);
    auto expected = gz18.startup_state;
    expected.vehicle_binding = {file.name, file.name};
    expected.gravitational_acceleration_meters_per_second_squared = 9.8;
    expected.load_condition_identifier = "laden";
    Require(vehicle_project::GenerateResolvedStartupState(reopened.project()) == expected,
            "the generated start-up record must reflect the saved settings");
    Require(NumberOf(reopened.project(), ProjectSettings::kGravity, kGravity) == 9.8 &&
                NumberOf(reopened.project(), ProjectSettings::kWheel,
                         "nominal_rolling_radius_meters") == 0.45 &&
                NumberOf(reopened.project(), ProjectSettings::kTrackCrossSection,
                         "track_gauge_meters") == 1.44 &&
                TokenOf(reopened.project(), ProjectSettings::kContactComputation,
                        "profile_origin_mode") == "track_station",
            "the settings written did not read back after saving and reopening");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 11) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_settings_editing GZ18_VEHICLE "
                     "GZ18_STARTUP_STATE GZ18_CONTACT IRW_VEHICLE IRW_STARTUP_STATE IRW_CONTACT "
                     "STRAIGHT_TRACK CROSS_SECTION WORK_DIRECTORY DATA_ROOT\n");
        return 2;
    }
    try {
        const ReferenceVehicle gz18 =
            editing_verification::LoadReferenceVehicle(argv[1], argv[2], argv[3], argv[7], argv[8]);
        const ReferenceVehicle irw =
            editing_verification::LoadReferenceVehicle(argv[4], argv[5], argv[6], argv[7], argv[8]);
        const std::filesystem::path work_directory = argv[9];
        std::filesystem::remove_all(work_directory);
        std::filesystem::create_directories(work_directory);

        VerifySettingsWords();
        VerifySeriesForceSettings(irw);
        VerifyTyreForceSettings(argv[10]);
        VerifySubsystemForceSettings(argv[10]);
        VerifyNestedDraftInvariants(argv[10]);
        VerifyLineRefusalLocations(gz18);
        VerifySimulationEditPreservesPreview(gz18, std::nullopt);
        VerifySimulationEditPreservesPreview(gz18, track_irregularity::AarTrackClass::kAar5);
        VerifyGravity(gz18);
        VerifyWheelRadiusReachesPreview(gz18);
        VerifyEditedGauge(gz18, argv[10]);
        VerifyCrossSectionRules(gz18);
        VerifyRailOriginMode(gz18);
        VerifyReadOnlySettings(gz18);
        VerifyReadOnlySettings(irw);
        VerifyContactSettingsNeedAContactRecord(gz18);
        VerifySettingsSurviveSavingAndReopening(gz18, work_directory);
        std::puts("vehicle project settings editing passed for GZ18 and IRW");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project settings editing: %s\n", error.what());
        return 1;
    }
}
