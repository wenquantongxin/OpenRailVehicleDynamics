#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <ios>
#include <iterator>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/load_resolved_startup_state.h"
#include "orvd/configuration/load_track_geometry.h"
#include "orvd/configuration/load_vehicle_contact_record.h"
#include "orvd/configuration/load_vehicle_definition.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/make_vehicle_project_from_vehicle_definition.h"
#include "orvd/vehicle_project/resolve_project_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project/vehicle_project_file_reading_and_writing.h"
#include "orvd/vehicle_project/vehicle_project_files_in_directory.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "orvd/vehicle_project/visual_definition.h"
#include "simulation_settings_example.h"
#include "vehicle_project_comparison.h"

// Vehicle projects saved as files of a directory of projects. Both bundled
// vehicles, opened as the modelling service opens them, and unfinished
// projects are written and read back as the same project, the visual
// definition equal as a JSON value, and writing what was read gives the same
// bytes. Reading refuses what is wrong with the document by naming its place,
// the key a station layout no longer has included; a project name that is not
// one is refused; a write that fails leaves the directory as it was; and only
// project files are listed.

namespace {

using namespace orvd;
using Json = nlohmann::json;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;
using vehicle_project::VehicleProjectFileLocation;
using vehicle_project_comparison::SameProject;

[[noreturn]] void Fail(const std::string& detail) {
    throw std::runtime_error(detail);
}

void Require(bool condition, const std::string& detail) {
    if (!condition) {
        Fail(detail);
    }
}

// `action` must throw `Refusal` with a message containing each of `places`.
template <typename Refusal, typename Action>
void RequireRefusal(Action action, std::initializer_list<std::string_view> places,
                    const std::string& what) {
    try {
        action();
    } catch (const Refusal& error) {
        for (const std::string_view place : places) {
            Require(
                std::string_view(error.what()).find(place) != std::string_view::npos,
                what + " was refused without naming " + std::string(place) + ": " + error.what());
        }
        return;
    }
    Fail(what + " was accepted");
}

std::string ReadBytes(const std::filesystem::path& path) {
    std::ifstream stream(path, std::ios::binary);
    Require(stream.is_open(), "'" + path.string() + "' cannot be opened");
    return {std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
}

void WriteBytes(const std::filesystem::path& path, const std::string& bytes) {
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);
    stream << bytes;
    stream.close();
    Require(!stream.fail(), "'" + path.string() + "' cannot be written");
}

// The names of everything in `directory`, sorted.
std::vector<std::string> EntriesOf(const std::filesystem::path& directory) {
    std::vector<std::string> entries;
    for (const std::filesystem::directory_entry& entry :
         std::filesystem::directory_iterator(directory)) {
        entries.push_back(entry.path().filename().string());
    }
    std::ranges::sort(entries);
    return entries;
}

// An empty directory of projects under the work directory, made afresh.
std::filesystem::path FreshDirectory(const std::filesystem::path& work_directory,
                                     const std::string& name) {
    const std::filesystem::path directory = work_directory / name;
    std::filesystem::remove_all(directory);
    std::filesystem::create_directories(directory);
    return directory;
}

struct ReferenceVehicleFiles {
    std::filesystem::path vehicle_definition;
    std::filesystem::path startup_state;
    std::filesystem::path contact_record;
    std::filesystem::path visual_definition;
};

// The project the modelling service opens from a vehicle's own files: the
// mechanical and contact definitions, resolved initial state and visual definition.
VehicleProject OpenAsTheModelingServiceDoes(const ReferenceVehicleFiles& files,
                                            const vehicle_project::ProjectTrack& track) {
    const auto data_root = files.contact_record.parent_path().parent_path().parent_path();
    VehicleProject project = vehicle_project::MakeVehicleProject(
        configuration::LoadVehicleDefinitionFromJsonFile(files.vehicle_definition),
        orvd::testing::kSimulationSettingsExample,
        configuration::LoadVehicleContactRecordFromJsonFile(files.contact_record, data_root));
    const configuration::ResolvedStartupState startup_state =
        configuration::LoadResolvedStartupStateFromJsonFile(files.startup_state);
    project.track = track;
    vehicle_project::ImportInitialState(project, startup_state);
    project.visual_definition =
        vehicle_project::ReadVisualDefinitionFromFile(files.visual_definition);
    return project;
}

// Writes `project` at `location` and reads it back: the same project, its
// visual definition equal as a JSON value. Writing what was read gives the
// same bytes again. Returns what was read.
VehicleProject RequireReadBackAsWritten(const VehicleProject& project,
                                        const VehicleProjectFileLocation& location,
                                        const std::string& what) {
    vehicle_project::WriteVehicleProjectFile(project, location);
    const std::filesystem::path path = vehicle_project::VehicleProjectFilePath(location);
    const std::string written = ReadBytes(path);
    const VehicleProject read = vehicle_project::ReadVehicleProjectFile(location);
    Require(SameProject(project, read), what + ": the project read back is not the one written");
    vehicle_project::WriteVehicleProjectFile(read, location);
    Require(ReadBytes(path) == written,
            what + ": writing the project read back did not give the same bytes again");
    return read;
}

// The file holds one JSON document with exactly the project file's keys, in
// two-space indentation and followed by one newline.
void RequireProjectFileLayout(const std::filesystem::path& project_path,
                              const std::filesystem::path& startup_state_path,
                              const std::string& what) {
    const std::string text = ReadBytes(project_path);
    Require(text.ends_with("}\n") && !text.ends_with("\n\n"),
            what + ": the file does not end in exactly one newline after its document");
    const Json document = Json::parse(text);
    std::vector<std::string> keys;
    for (const auto& [key, value] : document.items()) {
        keys.push_back(key);
    }
    std::ranges::sort(keys);
    const std::vector<std::string> expected_keys = {"model", "run"};
    Require(keys == expected_keys, what + ": the document does not hold exactly the project keys");
    for (const std::string& key : expected_keys) {
        Require(text.find("\n  \"" + key + "\": ") != std::string::npos,
                what + ": '" + key + "' is not written at two-space indentation");
    }

    const auto source = Json::parse(ReadBytes(startup_state_path));
    const auto& initial = document.at("model").at("initial_state");
    const auto& bodies = source.at("free_body_startup_states");
    Require(document.at("run").at("track").contains("geometry") &&
                initial.at("reference_frame") == "track" &&
                initial.at("free_bodies").size() == bodies.size(),
            what + ": wrong saved body count or reference frame");
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        const auto& saved = initial.at("free_bodies")[i];
        const auto& body = bodies[i];
        Require(saved.at("body_name") == body.at("body_name") &&
                    saved.at("position_meters") ==
                        Json{{"x", body.at("track_station_meters")},
                             {"y", body.at("lateral_offset_in_local_track_frame_meters")},
                             {"z", body.at("vertical_offset_in_local_track_frame_meters")}} &&
                    saved.at("rotation_reference_from_body") ==
                        body.at("rotation_local_track_from_body") &&
                    saved.at("body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_"
                             "per_second") == body.at("body_origin_velocity_in_inertial_expressed_"
                                                      "in_local_track_frame_meters_per_second") &&
                    saved.at("body_angular_velocity_in_inertial_expressed_in_body_frame_radians_"
                             "per_second") == body.at("body_angular_velocity_in_inertial_expressed_"
                                                      "in_body_frame_radians_per_second"),
                what + ": the saved body coordinates or velocities differ from the public record");
    }
    Require(initial.at("revolute_joints") == source.at("revolute_joint_startup_states") &&
                initial.at("ball_rpy_joints") == source.at("ball_rpy_joint_startup_states"),
            what + ": a saved joint coordinate or velocity differs from the public record");
}

void VerifyReferenceVehicleReadBackAsWritten(const VehicleProject& opened,
                                             const ReferenceVehicleFiles& files,
                                             const track_geometry::TrackGeometry& line,
                                             const std::filesystem::path& directory) {
    const std::string& vehicle_name = opened.vehicle_definition.vehicle_name;
    Require(opened.gravitational_acceleration_meters_per_second_squared.has_value() &&
                opened.contact_record.has_value() && !opened.initial_state.free_bodies.empty(),
            vehicle_name + " did not open with its gravity, contact record and poses");
    const Json public_visual = Json::parse(ReadBytes(files.visual_definition));
    const VehicleProjectFileLocation location{directory, "reference_" + vehicle_name};
    const VehicleProject read =
        RequireReadBackAsWritten(opened, location, vehicle_name + " opened from its files");
    const auto expected_start =
        configuration::LoadResolvedStartupStateFromJsonFile(files.startup_state);
    const auto generated = vehicle_project::GenerateResolvedStartupState(read);
    Require(generated == expected_start,
            vehicle_name + ": the resolved state changed after reopening");
    const auto assemble = [&](const auto& definition, const auto& startup) {
        auto system = configuration::AssembleVehicleSystem(
            definition, startup.gravitational_acceleration_meters_per_second_squared);
        auto initial = configuration::AssembleResolvedInitialContext(*system, startup, line);
        return std::pair{std::move(system), std::move(initial)};
    };
    const auto [original_system, original] = assemble(
        configuration::LoadVehicleDefinitionFromJsonFile(files.vehicle_definition), expected_start);
    const auto [project_system, reopened] =
        assemble(vehicle_project::GenerateVehicleDefinition(read), generated);
    const auto same_bits = [](const Eigen::VectorXd& left, const Eigen::VectorXd& right) {
        return left.size() == right.size() &&
               (left.size() == 0 ||
                std::memcmp(left.data(), right.data(), left.size() * sizeof(double)) == 0);
    };
    const auto& before = original.context();
    const auto& after = reopened.context();
    Require(
        same_bits(before.generalized_positions(), after.generalized_positions()) &&
            same_bits(before.generalized_velocities(), after.generalized_velocities()) &&
            same_bits(before.series_spring_damper_forces(), after.series_spring_damper_forces()) &&
            same_bits(before.nominal_forces(), after.nominal_forces()) &&
            std::ranges::equal(before.nominal_rail_offsets_meters(),
                               after.nominal_rail_offsets_meters(),
                               [](double a, double b) {
                                   return std::bit_cast<std::uint64_t>(a) ==
                                          std::bit_cast<std::uint64_t>(b);
                               }),
        vehicle_name + ": assembled state, preload or rail offsets changed after reopening");
    const auto path = vehicle_project::VehicleProjectFilePath(location);
    Require(Json::parse(ReadBytes(path)).at("model").at("visual_definition") == public_visual,
            vehicle_name + ": storing the visual parts changed the public asset's values");

    VehicleProject edited = read;
    auto& box = edited.visual_definition->boxes.front();
    box.size_meters.x() += 0.125;
    vehicle_project::WriteVehicleProjectFile(edited, location);
    Json expected = public_visual;
    expected["parts"][box.part_order]["size_meters"][0] = box.size_meters.x();
    Require(Json::parse(ReadBytes(path)).at("model").at("visual_definition") == expected,
            vehicle_name + ": changing one box affected another visual field");

    RequireProjectFileLayout(vehicle_project::VehicleProjectFilePath(location), files.startup_state,
                             vehicle_name);
}

void VerifyVisualColors(VehicleProject project, const std::filesystem::path& directory) {
    const Json original = Json::parse(vehicle_project::SerializeVisualDefinition(*project.visual_definition));
    const VehicleProjectFileLocation frozen{directory, "snapshot"};
    const auto save_and_freeze = [&](const std::string& name, std::optional<std::string> color) {
        auto expected = original;
        const auto paint = [&](auto& part) {
            part.color = color;
            if (color)
                expected.at("parts").at(part.part_order)["color"] = *color;
        };
        auto& visual = *project.visual_definition;
        paint(visual.boxes.front());
        paint(visual.cylinders.front());
        paint(visual.spheres.front());
        const VehicleProjectFileLocation saved{directory, name};
        project = RequireReadBackAsWritten(project, saved, name);
        vehicle_project::WriteFrozenVehicleProjectFile(project, frozen);
        for (const auto& location : {saved, frozen}) {
            const auto file = Json::parse(ReadBytes(vehicle_project::VehicleProjectFilePath(location)));
            Require(file.at("model").at("visual_definition") == expected,
                    name + ": stored colours or other visual fields differ");
        }
    };
    save_and_freeze("original", std::nullopt);
    save_and_freeze("painted", "#B54133");
    save_and_freeze("cleared", std::nullopt);
}

// Every kind word, in nested groups that also hold an empty one.
std::vector<vehicle_project::ElementGroup> NestedGroupsOfEveryKind() {
    std::vector<ElementReference> members;
    for (const ElementKind kind : vehicle_project::kElementKinds) {
        members.push_back({kind, std::string(vehicle_project::ElementKindWord(kind)) + "_member"});
    }
    const auto members_from = [&members](std::size_t first, std::size_t end) {
        return std::vector<ElementReference>(members.begin() + first, members.begin() + end);
    };
    const std::size_t third = members.size() / 3;
    return {{.name = "running_gear",
             .members = members_from(0, third),
             .subgroups = {{.name = "suspension",
                            .members = members_from(third, 2 * third),
                            .subgroups = {{.name = "contact",
                                           .members = members_from(2 * third, members.size())}}},
                           {.name = "still_empty"}}},
            {.name = "body_shell"}};
}

// Unfinished projects keep what they hold: GZ18 with a body of zero mass, a
// damper without an axis, a damper with an empty curve, a spring of zero
// nominal length, a free body without a pose, nested groups, no contact
// record and no visual definition; IRW with one interface's wheel joint
// reference null and another's an empty string.
void VerifyUnfinishedProjectsReadBackAsWritten(const VehicleProject& gz18,
                                               const VehicleProject& irw,
                                               const std::filesystem::path& directory) {
    VehicleProject unfinished_gz18 = gz18;
    configuration::VehicleDefinition& vehicle = unfinished_gz18.vehicle_definition;
    vehicle.rigid_bodies.push_back({.name = "body_of_zero_mass"});
    configuration::VehicleSeriesSpringViscousDamperDefinition damper_without_axis;
    damper_without_axis.name = "damper_without_axis";
    damper_without_axis.force_element_order = NextForceElementOrder(vehicle);
    vehicle.force_elements.series_spring_viscous_dampers.push_back(damper_without_axis);
    configuration::VehicleSaturatedPiecewiseLinearDamperDefinition damper_with_empty_curve;
    damper_with_empty_curve.name = "damper_with_empty_curve";
    damper_with_empty_curve.axis = "lateral";
    damper_with_empty_curve.force_element_order = NextForceElementOrder(vehicle);
    vehicle.force_elements.saturated_piecewise_linear_dampers.push_back(damper_with_empty_curve);
    vehicle.force_elements.point_plane_contacts.push_back(
        {.name = "ground",
         .reference_frame_name = "world",
         .opposite_frame_name = "body_of_zero_mass",
         .parameters = {1e5, 5000, 0.0001, 1, 0.004},
         .force_element_order = NextForceElementOrder(vehicle)});
    const orvd::forces::TimeCurve input{orvd::forces::TimeInterpolation::kNaturalCubic,
                                         {{-1, 2}, {.1000000003, 3}}};
    const orvd::forces::TimeCurve torque{orvd::forces::TimeInterpolation::kSmoothStep5,
                                          {{0, -0.3}, {1, 0.5}}};
    vehicle.force_elements.revolute_spring_dampers.push_back(
        {.name = "return_spring",
         .joint_name = "hinge",
         .parameters = {2.0, 0.1, input, torque},
         .force_element_order = NextForceElementOrder(vehicle)});
    vehicle.force_elements.prescribed_forces.push_back(
        {.name = "drive",
         .reference_frame_name = "world",
         .opposite_frame_name = "body_of_zero_mass",
         .parameters = {{2, 0, -1}, input},
         .force_element_order = NextForceElementOrder(vehicle)});
    vehicle.force_elements.point_to_point_linear_spring_dampers.push_back(
        {.name = "spring_of_zero_nominal_length",
         .reference_frame_name = vehicle.rigid_bodies.front().name,
         .opposite_frame_name = "body_of_zero_mass",
         .parameters = {.stiffness_newtons_per_meter = 1.0e5},
         .force_element_order = NextForceElementOrder(vehicle)});
    unfinished_gz18.initial_state.free_bodies.erase(
        unfinished_gz18.initial_state.free_bodies.begin());
    unfinished_gz18.element_groups = NestedGroupsOfEveryKind();
    unfinished_gz18.contact_record.reset();
    unfinished_gz18.visual_definition.reset();
    RequireReadBackAsWritten(unfinished_gz18, {directory, "unfinished_gz18"},
                             "the unfinished GZ18 project");

    const auto& contact = *gz18.contact_record;
    unfinished_gz18.unpaired_contact = contact.definition.declaration;
    RequireReadBackAsWritten(unfinished_gz18, {directory, "declaration_only"},
                             "contact declaration without root contact settings");
    unfinished_gz18.unpaired_contact = vehicle_project::ProjectContactSettings{
        contact.definition.wheel, contact.definition.computation};
    RequireReadBackAsWritten(unfinished_gz18, {directory, "settings_only"},
                             "root contact settings without a local declaration");

    VehicleProject unfinished_irw = irw;
    auto& interfaces = unfinished_irw.contact_record->definition.declaration.interfaces;
    Require(interfaces.size() >= 2, "IRW has fewer than two contact interfaces");
    interfaces[0].independent_wheel_revolute_joint_name.reset();
    interfaces[1].independent_wheel_revolute_joint_name = std::string();
    const VehicleProject read_irw = RequireReadBackAsWritten(
        unfinished_irw, {directory, "unfinished_irw"}, "the unfinished IRW project");
    const auto& read_interfaces = read_irw.contact_record->definition.declaration.interfaces;
    Require(!read_interfaces[0].independent_wheel_revolute_joint_name.has_value() &&
                read_interfaces[1].independent_wheel_revolute_joint_name == std::string(),
            "a null wheel joint reference and an empty one did not read back as themselves");
}

// The document `project` is written as, for a test to spoil.
Json WrittenDocument(const VehicleProject& project, const std::filesystem::path& directory) {
    const VehicleProjectFileLocation location{directory, "document_to_spoil"};
    vehicle_project::WriteVehicleProjectFile(project, location);
    return Json::parse(ReadBytes(vehicle_project::VehicleProjectFilePath(location)));
}

// Reading the project file holding `text` is refused, naming each of
// `places`.
void RequireReadingRefused(const std::string& text, const std::filesystem::path& directory,
                           std::initializer_list<std::string_view> places,
                           const std::string& what) {
    const VehicleProjectFileLocation location{directory, "spoiled_document"};
    WriteBytes(vehicle_project::VehicleProjectFilePath(location), text);
    RequireRefusal<std::invalid_argument>(
        [&] { (void)vehicle_project::ReadVehicleProjectFile(location); }, places,
        "reading a project file with " + what);
}

void VerifyReadingRefusesFaultyDocuments(const VehicleProject& project,
                                         const std::filesystem::path& directory) {
    const Json document = WrittenDocument(project, directory);

    Json faulty_settings = document;
    faulty_settings["run"].erase("simulation");
    RequireReadingRefused(faulty_settings.dump(), directory, {"$.run.simulation", "required"},
                          "missing simulation settings");
    faulty_settings = document;
    faulty_settings["run"]["simulation"].erase("frame_period_nanoseconds");
    RequireReadingRefused(faulty_settings.dump(), directory,
                          {"$.run.simulation.frame_period_nanoseconds", "required"},
                          "a missing playback frame interval");
    for (const std::string field : {"duration_nanoseconds", "frame_period_nanoseconds"}) {
        faulty_settings = document;
        faulty_settings["run"]["simulation"][field] = 1.5;
        RequireReadingRefused(faulty_settings.dump(), directory, {"$.run.simulation." + field, "integer"},
                              "a fractional nanosecond count");
    }
    faulty_settings = document;
    faulty_settings["run"]["simulation"]["integration"].erase("maximum_internal_steps_per_advance");
    RequireReadingRefused(
        faulty_settings.dump(), directory,
        {"$.run.simulation.integration.maximum_internal_steps_per_advance", "required"},
        "a missing integration budget");
    faulty_settings = document;
    faulty_settings["run"]["simulation"]["integration"]["schema_version"] = 1;
    RequireReadingRefused(faulty_settings.dump(), directory,
                          {"$.run.simulation.integration.schema_version", "unknown key"},
                          "a tool-specific integration key");
    auto newmark_project = project;
    newmark_project.simulation.integration.method = configuration::NewmarkIntegrationParameters{};
    faulty_settings = WrittenDocument(newmark_project, directory);
    for (const char* former : {"force", "tyre"}) {
        auto old = faulty_settings;
        old["run"]["simulation"]["integration"]["newton"]["scales"][former] = {{"correction", 1.0}};
        RequireReadingRefused(old.dump(), directory,
                              {std::string("$.run.simulation.integration.newton.scales.") + former, "unknown key"},
                              "a former Newton scale family");
    }
    faulty_settings["run"]["simulation"]["integration"]["newton"]["scales"]["series_force"]["residual"] = "bad";
    RequireReadingRefused(faulty_settings.dump(), directory,
                          {"$.run.simulation.integration.newton.scales.series_force.residual", "number"},
                          "a non-numeric Newton scale");

    Json old_shape = document;
    old_shape["model"]["initial_state"] = {{"reference_frame", "track"}, {"positions", Json::object()}};
    RequireReadingRefused(old_shape.dump(), directory, {"$.model.initial_state.positions", "unknown key"},
                          "the old positions object");

    Json former_key = document;
    former_key["model"]["contact_declaration"] = nullptr;
    RequireReadingRefused(former_key.dump(), directory, {"$.model.contact_declaration", "unknown key"},
                          "the former wheel-rail declaration key");
    former_key = document;
    former_key["run"]["contact"] = nullptr;
    RequireReadingRefused(former_key.dump(), directory, {"$.run.contact", "unknown key"},
                          "the former wheel-rail settings key");

    Json missing_frame = document;
    missing_frame["model"]["initial_state"].erase("reference_frame");
    RequireReadingRefused(missing_frame.dump(), directory,
                          {"$.model.initial_state.reference_frame", "required"},
                          "a missing initial reference frame");

    Json old_datum = document;
    old_datum["run"]["wheel_rail_contact"]["rail_profile_vertical_datum"] = {
        {"rail_profile_identifier", "uic60"}, {"offset_meters", 0.0}};
    RequireReadingRefused(old_datum.dump(), directory,
                          {"$.run.wheel_rail_contact.rail_profile_vertical_datum", "unknown key"},
                          "contact settings with a rail datum of the former format");

    Json unknown_key = document;
    unknown_key["vehicle_colour"] = "red";
    RequireReadingRefused(unknown_key.dump(2), directory, {"$.vehicle_colour"}, "an unknown key");
    auto invalid_color = document;
    auto& color = invalid_color["model"]["visual_definition"]["parts"][0]["color"];
    for (const char* invalid : {"#123456", "follow_style"}) {
        color = invalid;
        RequireReadingRefused(invalid_color.dump(), directory,
                              {"parts[0].color", invalid}, "a colour outside the palette");
    }

    // A station layout naming a reference body, as a project file written
    // before the layout lost that name holds it.
    Json layout_reference_body = document;
    layout_reference_body["model"]["vehicle_definition"]["mechanical_track_station_layout"]
                         ["reference_body_name"] = "carbody";
    RequireReadingRefused(
        layout_reference_body.dump(2), directory,
        {"$.model.vehicle_definition.mechanical_track_station_layout.reference_body_name"},
        "a station layout naming a reference body");

    Json missing_key = document;
    missing_key["model"].erase("element_groups");
    RequireReadingRefused(missing_key.dump(2), directory, {"$.model.element_groups"}, "a missing key");

    // A repeated key is gone from any parsed document, so it goes into the
    // text: the first pose's body name, stated twice.
    const std::string text = document.dump(2);
    const std::string body_name_line = "\"body_name\": " +
                                       document.at("model").at("initial_state")
                                           .at("free_bodies")
                                           .at(0)
                                           .at("body_name")
                                           .dump() +
                                       ",";
    const std::size_t first_pose_body_name =
        text.find(body_name_line, text.find("\"free_bodies\""));
    Require(first_pose_body_name != std::string::npos,
            "the first pose's body name is not in the written text");
    std::string repeated_key = text;
    repeated_key.insert(first_pose_body_name, body_name_line + " ");
    RequireReadingRefused(repeated_key, directory, {"$.model.initial_state.free_bodies[0]", "body_name"},
                          "a key repeated inside a pose");

    Json wrong_member_type = document;
    wrong_member_type["model"]["element_groups"] =
        Json::parse(R"([{"name": "bogie", "members": [{"kind": "rigid_body", "name": 7}],
                         "subgroups": []}])");
    RequireReadingRefused(wrong_member_type.dump(2), directory,
                          {"$.model.element_groups[0].members[0].name"},
                          "a group member whose name is a number");

    Json unknown_kind_word = document;
    unknown_kind_word["model"]["element_groups"] =
        Json::parse(R"([{"name": "bogie", "members": [], "subgroups": [{"name": "dampers",
                         "members": [{"kind": "damper", "name": "yaw_damper"}],
                         "subgroups": []}]}])");
    RequireReadingRefused(unknown_kind_word.dump(2), directory,
                          {"$.model.element_groups[0].subgroups[0].members[0].kind"},
                          "a group member whose kind word names no kind");

    for (const Json& not_an_object : {Json("drawn elsewhere"), Json::array(), Json(1.0)}) {
        Json visual_definition = document;
        visual_definition["model"]["visual_definition"] = not_an_object;
        RequireReadingRefused(visual_definition.dump(2), directory, {"$.model.visual_definition"},
                              "a visual definition that is " + not_an_object.dump());
    }

    const std::string gravity_key = "\"gravitational_acceleration_meters_per_second_squared\": ";
    std::string huge_gravity = text;
    const std::size_t gravity_value = huge_gravity.find(gravity_key) + gravity_key.size();
    huge_gravity.replace(gravity_value, huge_gravity.find(',', gravity_value) - gravity_value,
                         "1e999");
    RequireReadingRefused(huge_gravity, directory,
                          {"$.run.gravitational_acceleration_meters_per_second_squared"},
                          "a gravity binary64 cannot hold");

    RequireReadingRefused(text.substr(0, text.size() / 2), directory, {"syntax"},
                          "half of its document");
}

void VerifyProjectNamesAreIdentifiers(const VehicleProject& project,
                                      const std::filesystem::path& directory) {
    const std::vector<std::string> entries = EntriesOf(directory);
    for (const std::string& name : {std::string("my vehicle"), std::string("vehicles/gz18")}) {
        RequireRefusal<std::invalid_argument>(
            [&] { (void)vehicle_project::VehicleProjectFilePath({directory, name}); },
            {"'" + name + "'"}, "the project name '" + name + "'");
        RequireRefusal<std::invalid_argument>(
            [&] { vehicle_project::WriteVehicleProjectFile(project, {directory, name}); },
            {"'" + name + "'"}, "writing the project named '" + name + "'");
        RequireRefusal<std::invalid_argument>(
            [&] { (void)vehicle_project::ReadVehicleProjectFile({directory, name}); },
            {"'" + name + "'"}, "reading the project named '" + name + "'");
    }
    RequireRefusal<std::invalid_argument>(
        [&] { vehicle_project::WriteVehicleProjectFile(project, {directory, ""}); },
        {"vehicle project name"}, "writing a project without a name");
    Require(EntriesOf(directory) == entries, "a refused project name left something written");
}

void VerifyRoadRecordRoundtrip(const std::filesystem::path& directory) {
    configuration::VehicleDefinition mechanics{};
    mechanics.vehicle_name = "corner";
    mechanics.mechanical_definition_identifier = "corner";
    for (const char* name : {"base", "carrier", "wheel"}) {
        mechanics.rigid_bodies.push_back({
            .name = name, .mass_kilograms = 1.0,
            .inertia_moments_about_center_of_mass_kilogram_square_meters = Eigen::Vector3d::Ones()});
    }
    mechanics.rigid_bodies.front().moves_freely_in_world = true;
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()).toRotationMatrix();
    mechanics.angle_driven_frames.push_back(
        {"pivot", "base", {0.1, -0.2, 0.3}, rotation, Eigen::Vector3d::UnitZ(), "steering"});
    mechanics.prismatic_joints.push_back({"slide", "pivot", "carrier", Eigen::Vector3d::UnitZ(), 1.5});
    mechanics.revolute_joints.push_back({"spin", "carrier", "wheel", Eigen::Vector3d::UnitY(), 0.0});
    mechanics.active_torque_couples.push_back({"drive", "carrier", "wheel", "base"});
    const tyre_road_contact::Fe253Parameters tyre{
        .free_radius_meters = 0.5, .vertical_stiffness_newtons_per_meter = 800000.0,
        .vertical_damping_newton_seconds_per_meter = 1200.0, .nominal_load_newtons = 40000.0,
        .nominal_friction = 0.93, .longitudinal_slip_stiffness_newtons = 300000.0,
        .lateral_slip_stiffness_newtons = 250000.0, .lateral_stiffness_load_slope = 2.5,
        .sliding_slip = 0.3, .sliding_force_newtons = 33000.0, .asymptotic_force_newtons = 29000.0,
        .inflation_pressure_kilopascals = 700.0, .nominal_width_meters = 0.31,
        .relaxation_length_meters = 0.59, .rolling_resistance_coefficient = 0.015,
        .effective_radius_coefficient = 0.5, .lateral_stiffness_newtons_per_meter = 300000.0};
    mechanics.tyre_road_contacts.push_back({"contact", "wheel", tyre, 0.6, 0.4});

    auto project = vehicle_project::MakeVehicleProject(mechanics, orvd::testing::kSimulationSettingsExample);
    project.gravitational_acceleration_meters_per_second_squared = 9.81;
    project.initial_state.prismatic_joints.at(0) = {"slide", 0.25, -0.4};
    project.initial_state.tyre_lateral_forces.at(0) = {"contact", -13.0};
    const VehicleProjectFileLocation location{directory, "corner"};
    RequireReadBackAsWritten(project, location, "road contact and mechanical initial state");

    const auto mechanical_file = directory / "mechanics.json";
    const auto document = Json::parse(ReadBytes(vehicle_project::VehicleProjectFilePath(location)));
    auto definition = document.at("model").at("vehicle_definition");
    WriteBytes(mechanical_file, definition.dump());
    const auto read_mechanics = [&] {
        return configuration::LoadVehicleDefinitionFromJsonFile(mechanical_file);
    };
    const auto loaded = read_mechanics();
    Require(configuration_record_comparison::Same(mechanics, loaded), "standalone mechanics changed");

    auto& parameters = definition.at("tyre_road_contacts").at(0).at("parameters");
    const auto original = parameters;
    const auto file = directory / "properties.json";
    parameters = {{"file", file.filename().string()}};
    WriteBytes(mechanical_file, definition.dump());
    constexpr std::string_view parameters_path = "$.tyre_road_contacts[0].parameters";
    RequireRefusal<std::runtime_error>(read_mechanics, {parameters_path, file.string()},
                                      "a missing parameter file");
    WriteBytes(file, original.dump());
    Require(configuration_record_comparison::Same(loaded, read_mechanics()), "referenced parameters changed");
    auto invalid_parameters = original;
    invalid_parameters.erase("relaxation_length_meters");
    WriteBytes(file, invalid_parameters.dump());
    RequireRefusal<std::invalid_argument>(
        read_mechanics, {parameters_path, file.string(), "relaxation_length_meters", "required"},
        "an incomplete parameter file");
    invalid_parameters = original;
    invalid_parameters["extra"] = 1.0;
    WriteBytes(file, invalid_parameters.dump());
    RequireRefusal<std::invalid_argument>(
        read_mechanics, {parameters_path, file.string(), "extra", "unknown"}, "an extra parameter field");

    const auto invalid_path = directory / "invalid_channel.json";
    for (const auto& [family, field] : {std::pair{"angle_driven_frames", "angle_channel_name"},
                                       std::pair{"active_torque_couples", "channel_name"}}) {
        auto invalid = document;
        invalid["model"]["vehicle_definition"][family][0][field] = "axle/input";
        WriteBytes(invalid_path, invalid.dump());
        RequireRefusal<std::invalid_argument>(
            [&] { (void)vehicle_project::ReadProjectDocument(invalid_path, directory); },
            {family, field, "axle/input", "local name"}, "an input channel with an instance separator");
    }

    auto manifest = document;
    const Json source{{"file", vehicle_project::VehicleProjectFilePath(location).filename().string()}};
    const Json overrides{
        {"prismatic_joints", {{{"target", "slide"}, {"linear_rate_meters_per_second", 0.75}}}},
        {"tyre_lateral_forces", {{{"target", "contact"}, {"lateral_force_newtons", 27.0}}}}};
    manifest["model"]["subsystems"] = {
        {{"name", "left"}, {"definition", source}, {"initial_values", overrides}},
        {{"name", "right"}, {"definition", source}, {"initial_values", Json::object()}}};
    const auto path = directory / "pair.json";
    WriteBytes(path, manifest.dump());
    auto pair = vehicle_project::ReadProjectDocument(path, directory);
    const auto run = configuration::AssembleMechanicalSystem(
        vehicle_project::ResolveProjectAssemblyInput(pair, nullptr));
    const auto& model = run.vehicle_system->model();
    const auto& context = *run.initial_context;
    const auto check_corner = [&](const std::string& scope, double rate, double lateral_force) {
        const auto slide = model.GetJointByName(scope + ".slide");
        const auto tyre_index = run.vehicle_system->tyre_road_contact_force_plan()->tyre_index(scope + ".contact");
        Require(context.generalized_positions()[model.GetJointPositionRange(slide).start()] == 0.25 &&
                    context.generalized_velocities()[model.GetJointVelocityRange(slide).start()] == rate &&
                    context.tyre_lateral_forces()[tyre_index] == lateral_force,
                scope + " lost its initial displacement, slide speed or tyre force");
    };
    check_corner("left", 0.75, 27.0);
    check_corner("right", -0.4, -13.0);

    auto& state = *pair.model.subsystems.front().model.initial_state;
    state.prismatic_joints.front().joint_name = "spin";
    RequireRefusal<std::invalid_argument>(
        [&] { (void)vehicle_project::ResolveProjectAssemblyInput(pair, nullptr); },
        {"initial_state.prismatic_joints", "left/spin"}, "a prismatic initial row naming a revolute joint");
    state.prismatic_joints.front().joint_name = "slide";
    state.tyre_lateral_forces.clear();
    RequireRefusal<std::invalid_argument>(
        [&] { (void)vehicle_project::ResolveProjectAssemblyInput(pair, nullptr); },
        {"initial_state.tyre_lateral_forces", "left/contact"}, "a missing tyre initial row");
}

// A write that cannot complete its document leaves the file it would replace
// byte for byte as it was, and no pending file.
template <typename Spoil>
void RequireSpoiledWriteRefused(const VehicleProject& project,
                                const VehicleProjectFileLocation& location, Spoil spoil,
                                std::string_view place, const std::string& what) {
    const std::filesystem::path path = vehicle_project::VehicleProjectFilePath(location);
    const std::string kept = ReadBytes(path);
    const std::vector<std::string> entries = EntriesOf(location.directory);
    VehicleProject spoiled = project;
    spoil(spoiled);
    RequireRefusal<std::invalid_argument>(
        [&] { vehicle_project::WriteVehicleProjectFile(spoiled, location); }, {place},
        "writing a project with " + what);
    Require(ReadBytes(path) == kept, "writing a project with " + what + " changed the file");
    Require(EntriesOf(location.directory) == entries,
            "writing a project with " + what + " left something in the directory");
}

void VerifyFailedWritesLeaveTheDirectoryAsItWas(const VehicleProject& project,
                                                const std::filesystem::path& directory) {
    const VehicleProjectFileLocation location{directory, "kept_project"};
    vehicle_project::WriteVehicleProjectFile(project, location);
    constexpr double kNotANumber = std::numeric_limits<double>::quiet_NaN();
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            std::get<configuration::OdeIntegrationParameters>(spoiled.simulation.integration.method)
                .relative_tolerance = kNotANumber;
        },
        "$.run.simulation.integration.relative_tolerance", "a tolerance that is not a number");
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            spoiled.gravitational_acceleration_meters_per_second_squared =
                std::numeric_limits<double>::infinity();
        },
        "$.run.gravitational_acceleration_meters_per_second_squared", "an infinite gravity");
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            spoiled.initial_state.free_bodies.at(1).position_meters.y() = kNotANumber;
        },
        "$.model.initial_state.free_bodies[1]", "a position component that is not a number");
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            spoiled.vehicle_definition.rigid_bodies.at(2).mass_kilograms = kNotANumber;
        },
        "$.model.vehicle_definition.rigid_bodies[2]", "a mass that is not a number");
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            spoiled.gravitational_acceleration_meters_per_second_squared.reset();
        },
        "$.run.gravitational_acceleration_meters_per_second_squared", "no gravity");
    RequireSpoiledWriteRefused(
        project, location,
        [](VehicleProject& spoiled) {
            spoiled.visual_definition->boxes.front().size_meters.x() =
                std::numeric_limits<double>::infinity();
        },
        "$.model.visual_definition.parts", "a box side that is not finite");

    const std::filesystem::path missing_directory = directory / "missing_directory";
    const std::vector<std::string> entries = EntriesOf(directory);
    RequireRefusal<std::ios_base::failure>(
        [&] { vehicle_project::WriteVehicleProjectFile(project, {missing_directory, "lost"}); },
        {}, "writing into a directory that does not exist");
    Require(!std::filesystem::exists(missing_directory) && EntriesOf(directory) == entries,
            "writing into a directory that does not exist created something");
}

void VerifyOnlyProjectFilesAreListed(const VehicleProject& project,
                                     const std::filesystem::path& directory) {
    vehicle_project::WriteVehicleProjectFile(project, {directory, "second_project"});
    vehicle_project::WriteVehicleProjectFile(project, {directory, "First-project.1"});
    WriteBytes(directory / "pending_project.vehicle_project.json.pending", "{}\n");
    WriteBytes(directory / "other_document.json", "{}\n");
    WriteBytes(directory / "not a name.vehicle_project.json", "{}\n");
    std::filesystem::create_directory(directory / "folder.vehicle_project.json");
    Require(vehicle_project::ListVehicleProjectNames(directory) ==
                std::vector<std::string>{"First-project.1", "second_project"},
            "the projects listed are not exactly the project files, sorted");
    const std::filesystem::path missing_directory = directory / "missing_directory";
    RequireRefusal<std::filesystem::filesystem_error>(
        [&] { (void)vehicle_project::ListVehicleProjectNames(missing_directory); },
        {missing_directory.string()}, "listing a directory that does not exist");
}

// A visual definition file is taken in only when it holds one JSON object.
void VerifyVisualDefinitionFilesAreReadStrictly(const std::filesystem::path& directory) {
    const auto require_refused = [&directory](const std::string& text, std::string_view place,
                                              const std::string& what) {
        const std::filesystem::path path = directory / "visual_definition.json";
        WriteBytes(path, text);
        RequireRefusal<std::invalid_argument>(
            [&] { (void)vehicle_project::ReadVisualDefinitionFromFile(path); }, {place},
            "a visual definition file holding " + what);
    };
    require_refused("[{\"name\": \"carbody\"}]", "$", "an array");
    require_refused("{\"parts\": [], \"parts\": []}", "$.parts", "a repeated key");
    require_refused("{\"parts\": [1e999]}", "$.parts[0]", "a number binary64 cannot hold");
    const std::filesystem::path missing_file = directory / "missing_visual_definition.json";
    RequireRefusal<std::runtime_error>(
        [&] { (void)vehicle_project::ReadVisualDefinitionFromFile(missing_file); },
        {missing_file.string()}, "a visual definition file that does not exist");
}

void VerifySubsystemDocuments(const ReferenceVehicleFiles& files, const VehicleProject& vehicle,
                              const std::filesystem::path& directory) {
    namespace fs = std::filesystem;
    using vehicle_project::InitialStateReferenceFrame;
    using vehicle_project::ReadProjectDocument;
    using vehicle_project::ResolveSubsystemInitialStates;
    using vehicle_project::WriteProjectDocument;
    const fs::path data_root = files.vehicle_definition.parent_path().parent_path().parent_path();
    const auto local = [](const fs::path& name) { return Json{{"file", name.generic_string()}}; };
    const auto library = [&](const fs::path& name) {
        return Json{{"data_file", name.lexically_relative(data_root).generic_string()}};
    };
    const auto put = [](const fs::path& file, const Json& value) {
        WriteBytes(file, value.dump());
    };
    const auto instance = [](std::string name, Json file, Json values) {
        return Json{{"name", name}, {"definition", file}, {"initial_values", values}};
    };
    const auto position = [](const char* target, double station) {
        return Json{{"free_bodies",
                     Json::array({{{"target", target}, {"position_meters", {{"x", station}}}}})}};
    };
    const auto cube_file =
        data_root /
        "apps/vehicle_modeling_web/project_templates/single_body.vehicle_project.json";
    auto cube = Json::parse(ReadBytes(cube_file));
    auto& cube_model = cube.at("model");
    auto& original_body = cube_model.at("initial_state").at("free_bodies").at(0);
    original_body["position_meters"]["y"] = 2.25;
    original_body["body_name"] = "frame.local";
    cube_model.at("vehicle_definition").at("rigid_bodies").at(0)["name"] = "frame.local";
    cube_model.at("visual_definition").at("parts").at(0)["body_name"] = "frame.local";
    const auto child_dir = FreshDirectory(directory, "parts");
    put(child_dir / "cube.json", cube);
    WriteProjectDocument(ReadProjectDocument(child_dir / "cube.json", data_root),
                         child_dir / "cube-saved.json");
    Require(Json::parse(ReadBytes(child_dir / "cube-saved.json")) == cube,
            "dotted local name did not round-trip");

    // The saved component can run on its own. Its private run is deliberately unavailable
    // at use time; resolving the shared component must only read the model.
    cube["run"] = local("standalone-run.json");
    put(child_dir / "cube-saved.json", cube);
    auto bogie = cube;
    bogie["model"]["initial_state"]["reference_frame"] = "track";
    put(child_dir / "bogie.json", bogie);
    auto car = cube;
    auto& car_model = car.at("model");
    car_model["vehicle_definition"] = library(files.vehicle_definition);
    car_model["initial_state"] = {{"from_resolved_startup", library(files.startup_state)}};
    car_model["wheel_rail_contact_declaration"] = {{"from_contact_record", library(files.contact_record)}};
    car_model["visual_definition"] = library(files.visual_definition);
    car_model["subsystems"] = Json::array(
        {instance("front_bogie", local("parts/bogie.json"), position("frame.local", 7.85))});
    car["run"] = nullptr;
    put(directory / "car.json", car);

    const VehicleProjectFileLocation root_location{directory, "parent"};
    vehicle_project::WriteVehicleProjectFile(vehicle, root_location);
    const auto file = vehicle_project::VehicleProjectFilePath(root_location);
    auto root = Json::parse(ReadBytes(file));
    auto& children = root.at("model").at("subsystems");
    auto values = position("front_bogie/frame.local", 307.85);
    const Json orientation{{"w", 0.5}, {"x", -0.5}, {"y", 0.5}, {"z", -0.5}};
    values["free_bodies"][0]["rotation_reference_from_body"] = orientation;
    const char* velocity_key =
        "body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second";
    values["free_bodies"][0][velocity_key] = {{"z", 12.0}};
    children = Json::array({instance("a", local("car.json"), values),
                            instance("b", local("car.json"), Json::object()),
                            instance("cube", local("parts/cube-saved.json"), Json::object())});
    root["run"]["track"]["cross_section"] =
        library(data_root / "track_library/cross_sections/standard_gauge.json");
    auto& links = root["model"]["vehicle_definition"]["force_elements"];
    links.push_back({{"kind", "point_to_point_hysteretic_spring"},
                     {"name", "coupler"},
                     {"reference_frame_name", "a/rear_coupler_mount"},
                     {"opposite_frame_name", "b/front_coupler_mount"},
                     {"nominal_length_meters", 0.8},
                     {"stiffness_newtons_per_meter", 8e6},
                     {"hysteresis_ratio", 0.25},
                     {"hysteresis_transition_speed_meters_per_second", 0.001}});
    root["run"]["wheel_rail_contact"] = {
        {"parameters", {{"from_contact_record", library(files.contact_record)}}}};
    root["run"]["gravitational_acceleration_meters_per_second_squared"] = 3.71;
    root["run"]["load_condition_identifier"] = "parent_condition";
    put(file, root);
    const auto document = ReadProjectDocument(file, data_root);
    Require(
        document.run->gravitational_acceleration_meters_per_second_squared == 3.71 &&
            document.run->load_condition_identifier == "parent_condition",
        "child startup changed the parent's run");
    const auto states = ResolveSubsystemInitialStates(document.model);
    const auto& first = states.at(2).initial_state;
    const auto& second = states.at(4).initial_state;
    const auto& body = first.free_bodies.at(0);
    auto expected_carriers = vehicle.initial_state.contact_carriers;
    for (auto& carrier : expected_carriers)
        carrier.carrier_name = "a/" + carrier.carrier_name;
    Require(states.at(1).initial_state.reference_frame == InitialStateReferenceFrame::kTrack &&
                states.at(1).initial_state.contact_carriers == expected_carriers &&
                first.reference_frame == InitialStateReferenceFrame::kTrack &&
                states.at(5).initial_state.reference_frame == InitialStateReferenceFrame::kWorld &&
                states.at(5).initial_state.free_bodies.at(0).body_name == "cube/frame.local" &&
                states.at(2).instance_path == "a/front_bogie" &&
                body.body_name == "a/front_bogie/frame.local",
            "mixed coordinates, source addresses or imported wheel loads were lost");
    Require(
        body.position_meters == Eigen::Vector3d(307.85, 2.25, -0.5) &&
            body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second ==
                Eigen::Vector3d(0.0, 0.0, 12.0) &&
            body.rotation_reference_from_body == Eigen::Quaterniond(0.5, -0.5, 0.5, -0.5) &&
            second.free_bodies.at(0).position_meters == Eigen::Vector3d(7.85, 2.25, -0.5),
        "outer overrides changed the inherited components or the other instance");
    const auto destination = FreshDirectory(directory, "elsewhere") / "assembled.json";
    WriteProjectDocument(document, destination);
    const auto saved = Json::parse(ReadBytes(destination));
    Require(saved["model"]["subsystems"][0]["definition"] == local("../car.json") &&
                saved["run"]["wheel_rail_contact"] == root["run"]["wheel_rail_contact"] &&
                saved["model"]["vehicle_definition"]["force_elements"] == links,
            "Save As lost source references or changed parent-owned force endpoints");
    Require(ResolveSubsystemInitialStates(ReadProjectDocument(destination, data_root).model)
                    .at(2)
                    .initial_state == first,
            "relocated document no longer resolves its references");

    // Direct editing keeps the three-car manifest live for its next import.
    const auto examples = FreshDirectory(directory, "examples");
    const auto consists = FreshDirectory(examples, "consists");
    fs::create_symlink(data_root / "vehicle_library/gz18/subsystem.json", examples / "subsystem.json");
    const auto train_path = consists / "three_car.json";
    fs::copy_file(data_root / "vehicle_library/gz18/consists/three_car.json", train_path);
    auto expected_train = Json::parse(ReadBytes(train_path));
    auto train = ReadProjectDocument(train_path, data_root);
    auto& middle = train.model.subsystems.at(1).model;
    auto& bogies = middle.initial_state->free_bodies;
    auto& station = std::ranges::find(bogies, "front_bogie_frame",
                                      &vehicle_project::FreeBodyInitialState::body_name)->position_meters.x();
    Require(station == -15.750000000000002, "the imported station lost precision");
    station = -15.0;
    WriteProjectDocument(train, train_path);
    expected_train["model"]["subsystems"][1]["initial_values"]["free_bodies"][1]["position_meters"]["x"] = -15.0;
    Require(Json::parse(ReadBytes(train_path)) == expected_train,
            "a single station edit must preserve all three references, other stations and couplers");
    ++middle.vehicle_definition.rigid_bodies.front().mass_kilograms;
    WriteProjectDocument(train, train_path);
    const auto train_rows = Json::parse(ReadBytes(train_path)).at("model").at("subsystems");
    Require(train_rows[0] == expected_train["model"]["subsystems"][0] &&
                train_rows[1].contains("model") &&
                train_rows[2] == expected_train["model"]["subsystems"][2],
            "a mechanical edit must embed only its own source-manifest instance");

    // Ordinary project saves retain the wheel points even when all run settings were borrowed.
    auto external_run = root;
    put(directory / "run.json", root.at("run"));
    external_run["run"] = local("run.json");
    put(directory / "external.json", external_run);
    const VehicleProjectFileLocation standalone{directory, "standalone"};
    vehicle_project::WriteVehicleProjectFile(
        vehicle_project::EditableProject(ReadProjectDocument(directory / "external.json", data_root)),
        standalone);
    const auto owned = Json::parse(ReadBytes(vehicle_project::VehicleProjectFilePath(standalone)));
    const auto binding = Json::parse(ReadBytes(files.contact_record)).at("wheel").at("profile");
    const auto expected_profile = Json::parse(ReadBytes(data_root / binding.at("profile_path").get<std::string>()));
    const auto& owned_contact = owned.at("run").at("wheel_rail_contact");
    Require(owned_contact.at("parameters").at("wheel").at("profile") == expected_profile,
            "ordinary project save still borrows the wheel settings from a vehicle source");

    // Each import takes the current file contents, including nested models.
    auto draft = vehicle_project::EditableProject(ReadProjectDocument(cube_file, data_root));
    const auto add = [&](std::string name, const fs::path& source) {
        vehicle_project::AppendSubsystemFromFile(draft, std::move(name), {false, source}, data_root);
    };
    add("lead", directory / "car.json");
    add("rear", directory / "car.json");
    add("bogie", child_dir / "bogie.json");
    auto& lead_mass = draft.subsystems[0].model.vehicle_definition.rigid_bodies.front().mass_kilograms;
    const double original_mass = lead_mass;
    lead_mass += 100.0;
    Require(draft.subsystems[1].model.vehicle_definition.rigid_bodies.front().mass_kilograms ==
                original_mass, "editing a body changed a sibling instance");
    const VehicleProjectFileLocation snapshot{FreshDirectory(directory, "added_snapshot"), "parent"};
    vehicle_project::WriteFrozenVehicleProjectFile(draft, snapshot);
    const auto frozen = vehicle_project::ReadVehicleProjectFile(snapshot, snapshot.directory);
    const auto stored_root = Json::parse(ReadBytes(vehicle_project::VehicleProjectFilePath(snapshot)));
    Require(stored_root.at("model").at("subsystems").at(0).at("model").at("subsystems")
                .at(0).contains("model") &&
                frozen.subsystems[0].model.vehicle_definition.rigid_bodies.front().mass_kilograms == lead_mass &&
                frozen.subsystems[1].model.vehicle_definition.rigid_bodies.front().mass_kilograms == original_mass,
            "freezing lost the independent nested models");
    Require(std::ranges::equal(ResolveSubsystemInitialStates(vehicle_project::ProjectModel(frozen)),
                               ResolveSubsystemInitialStates(vehicle_project::ProjectModel(draft)),
                               [](const auto& stored, const auto& start) {
                                   return stored.instance_path == start.instance_path &&
                                          stored.initial_state == start.initial_state;
                               }),
            "the frozen draft did not retain its appended definitions and imported initial states");

    const auto source = directory / "car.json";
    const auto copy = destination.parent_path() / "my-car.json";
    const auto original_bytes = ReadBytes(source);
    WriteProjectDocument(ReadProjectDocument(source, data_root), copy);
    // A runless definition exposes its own contact objects and borrows unchanged resources.
    const auto component = ReadProjectDocument(copy, data_root);
    auto editing = vehicle_project::EditableProject(component);
    Require(vehicle_project::ElementKindRecords<ElementKind::kContactCarrier>::Records(editing)
                    ->size() == vehicle.initial_state.contact_carriers.size(),
            "the runless definition hid its contact carriers");
    const auto mass = ++editing.vehicle_definition.rigid_bodies.front().mass_kilograms;
    WriteProjectDocument(
        {vehicle_project::ProjectModel(editing), component.run, editing.file_sources}, copy);
    const auto stored = Json::parse(ReadBytes(copy));
    const auto& stored_model = stored.at("model");
    Require(stored.at("run").is_null() &&
                stored_model["vehicle_definition"]["rigid_bodies"][0]["mass_kilograms"] == mass &&
                stored_model["wheel_rail_contact_declaration"] == car_model["wheel_rail_contact_declaration"] &&
                stored_model["visual_definition"] == car_model["visual_definition"] &&
                stored_model["initial_state"] == car_model["initial_state"] &&
                ReadBytes(source) == original_bytes,
            "saving the personal definition changed the library or lost an unchanged import");

    // Editing a runnable child as a definition keeps its original run reference.
    put(child_dir / "standalone-run.json", Json::parse(ReadBytes(cube_file)).at("run"));
    const auto child = ReadProjectDocument(child_dir / "bogie.json", data_root);
    auto child_edit = vehicle_project::EditableProject(child);
    ++child_edit.vehicle_definition.rigid_bodies.front().mass_kilograms;
    WriteProjectDocument(
        {vehicle_project::ProjectModel(child_edit), child.run, child_edit.file_sources},
        child_dir / "bogie.json");
    Require(Json::parse(ReadBytes(child_dir / "bogie.json")).at("run") ==
                local("standalone-run.json"),
            "saving the runnable definition replaced its run reference");

    // Replace the same source, then import it again. Existing cars keep their contents.
    WriteProjectDocument({vehicle_project::ProjectModel(editing), component.run, editing.file_sources}, source);
    add("new_car", source);
    Require(draft.subsystems.back().model.vehicle_definition.rigid_bodies.front().mass_kilograms == mass &&
                draft.subsystems[1].model.vehicle_definition.rigid_bodies.front().mass_kilograms == original_mass,
            "a later import did not use the current source independently");
    put(source, car);
    // Saving an ordinary project or a snapshot does not need its imported vehicles.
    fs::rename(source, source.string() + ".moved");
    const VehicleProjectFileLocation detached{FreshDirectory(directory, "detached"), "parent"};
    vehicle_project::WriteVehicleProjectFile(draft, detached);
    const auto reopened = vehicle_project::ReadVehicleProjectFile(detached);
    const VehicleProjectFileLocation relocated{FreshDirectory(directory, "relocated"), "copy"};
    vehicle_project::WriteVehicleProjectFile(reopened, relocated);
    const auto archived = vehicle_project::ReadVehicleProjectFile(relocated);
    Require(archived.subsystems[0].model.vehicle_definition.rigid_bodies.front().mass_kilograms ==
                original_mass + 100 &&
                archived.subsystems[1].model.vehicle_definition.rigid_bodies.front().mass_kilograms == original_mass &&
                archived.subsystems.back().model.vehicle_definition.rigid_bodies.front().mass_kilograms == mass,
            "Save As reloaded a vehicle source");
    fs::rename(source.string() + ".moved", source);
    children[0]["initial_values"] = Json::object();
    put(file, root);
    Require(ResolveSubsystemInitialStates(ReadProjectDocument(file, data_root).model)
                    .at(2)
                    .initial_state.free_bodies.at(0)
                    .position_meters.x() == 7.85,
            "removing the outer assignment must expose the inner station");
    const auto refused = [&](std::initializer_list<std::string_view> places) {
        put(file, root);
        RequireRefusal<std::invalid_argument>([&] { (void)ReadProjectDocument(file, data_root); },
                                              places, "invalid subsystem document");
    };
    children[0]["initial_values"] = values;
    children[0]["initial_values"]["free_bodies"].push_back(values["free_bodies"][0]);
    refused({"free_bodies[1]", "frame.local"});
    children[0]["initial_values"] = position("front_bogie/absent", 0);
    auto& overrides = children[0]["initial_values"]["free_bodies"];
    overrides.push_back({{"target", "front_bogie/absent"}, {"position_meters", {{"y", 5.0}}}});
    overrides.push_back(values["free_bodies"][0]);
    put(file, root);
    refused({"'a'", "'front_bogie/absent'"});
    children[0]["initial_values"] = Json::object();
    car_model["subsystems"][0]["definition"] = local(file.filename());
    put(directory / "car.json", car);
    refused({"cyclic", "a/front_bogie"});
    cube_model["vehicle_definition"]["rigid_bodies"][0]["name"] = "body/bad";
    put(child_dir / "cube.json", cube);
    children[0]["definition"] = local("parts/cube.json");
    refused({"cube.json", "rigid_bodies[0].name", "body/bad"});
}

// The preload components an element keeps are left out of its record when there are none.
// An instance inherits those of its definition until it states its own, or that it has none.
void VerifyKeptPreloadComponents(const std::filesystem::path& data_root,
                                 const std::filesystem::path& directory) {
    using Marks = std::array<bool, 3>;
    constexpr char kKey[] = "components_kept_by_preload";
    const auto marks = [](vehicle_project::SubsystemDefinition& model) -> Marks& {
        return std::ranges::find(
                   model.initial_state->translational_spring_dampers, "front_left_air_spring",
                   &configuration::TranslationalSpringDamperNominalForce::element_name)
            ->components_kept_by_preload;
    };
    auto car = vehicle_project::ReadProjectDocument(
        data_root / "vehicle_library/gz18/subsystem.json", data_root);
    marks(car.model) = {false, false, true};
    vehicle_project::WriteProjectDocument(car, directory / "car.json");
    const auto car_rows = Json::parse(ReadBytes(directory / "car.json"))
                              .at("model").at("initial_state").at("value")
                              .at("translational_spring_dampers");
    Require(std::ranges::count_if(car_rows, [&](const Json& row) { return row.contains(kKey); }) == 1 &&
                car_rows.at(0).at(kKey) == Json::array({"z"}),
            "a record does not state the components it keeps, or states that it keeps none");

    const auto file = directory / "train.json";
    auto consist =
        Json::parse(ReadBytes(data_root / "vehicle_library/gz18/consists/three_car.json"));
    auto& cars = consist.at("model").at("subsystems");
    for (auto& instance : cars) instance["definition"] = {{"file", "car.json"}};
    WriteBytes(file, consist.dump());
    const auto assignment = [&](Json axes) {
        return Json::array({{{"target", "front_left_air_spring"}, {kKey, std::move(axes)}}});
    };
    const Json none = Json::array();
    const auto edit = [&](const std::array<Marks, 3>& kept, const std::array<Json, 3>& stated) {
        auto train = vehicle_project::ReadProjectDocument(file, data_root);
        for (std::size_t i = 0; i < kept.size(); ++i)
            marks(train.model.subsystems[i].model) = kept[i];
        vehicle_project::WriteProjectDocument(train, file);
        const auto saved = Json::parse(ReadBytes(file)).at("model").at("subsystems");
        auto reopened = vehicle_project::ReadProjectDocument(file, data_root);
        for (std::size_t i = 0; i < kept.size(); ++i) {
            const auto& name = reopened.model.subsystems[i].name;
            Require(saved[i].contains("definition") &&
                        saved[i].at("initial_values").value("translational_spring_dampers", none) ==
                            stated[i],
                    name + " does not state just the components it keeps");
            Require(marks(reopened.model.subsystems[i].model) == kept[i],
                    name + " keeps other components when it is reopened");
        }
    };
    edit({Marks{false, false, true}, Marks{false, true, true}, Marks{}},
         {none, assignment({"y", "z"}), assignment(none)});
    edit({Marks{}, Marks{}, Marks{false, false, true}},
         {assignment(none), assignment(none), assignment({"z"})});

    for (const Json& axes : {Json::array({"z", "z"}), Json::array({"w"}), Json("z")}) {
        cars[0]["initial_values"]["translational_spring_dampers"] = assignment(axes);
        WriteBytes(file, consist.dump());
        RequireRefusal<std::invalid_argument>(
            [&] { (void)vehicle_project::ReadProjectDocument(file, data_root); }, {kKey},
            "a wrong set of axes");
    }
}

// The preloads of a train's couplers are initial values of the train. A model that uses the
// train can state its own, among them zero and not kept.
void VerifyCouplerPreloads(const std::filesystem::path& data_root,
                           const std::filesystem::path& directory) {
    using vehicle_project::ReadProjectDocument;
    using vehicle_project::WriteProjectDocument;
    const auto couplers_of = [](vehicle_project::SubsystemDefinition& model) -> auto& {
        return model.initial_state.value().point_to_point_hysteretic_springs;
    };
    const auto train_file = directory / "train.json", user_file = directory / "user.json";
    auto train = ReadProjectDocument(
        data_root / "vehicle_library/gz18/consists/three_car.json", data_root);
    couplers_of(train.model) = {{"coupler_12", -8000.0, true}, {"coupler_23", 8000.0, false}};
    WriteProjectDocument(train, train_file);

    const auto train_json = Json::parse(ReadBytes(train_file));
    auto user = train_json;
    user["model"]["initial_state"] = nullptr;
    user["model"]["vehicle_definition"]["force_elements"] = Json::array();
    user["model"]["subsystems"] = Json::array({{{"name", "train"},
                                                {"definition", {{"file", "train.json"}}},
                                                {"initial_values", Json::object()}}});
    WriteBytes(user_file, user.dump());
    auto document = ReadProjectDocument(user_file, data_root);
    auto& used = document.model.subsystems.front().model;
    Require(couplers_of(used) == couplers_of(train.model),
            "a train did not bring the preloads of its couplers");
    couplers_of(used).front() = {"coupler_12", 0.0, false};
    WriteProjectDocument(document, user_file);
    user["model"]["subsystems"][0]["initial_values"]["point_to_point_hysteretic_springs"] =
        Json::array({{{"target", "coupler_12"},
                      {"axial_force_newtons", 0.0},
                      {"kept_by_preload", false}}});
    Require(Json::parse(ReadBytes(user_file)) == user,
            "a changed coupler preload is not an initial value beside the reference to the train");
    auto reread = ReadProjectDocument(user_file, data_root);
    Require(couplers_of(reread.model.subsystems.front().model) == couplers_of(used),
            "the preloads of the couplers were not read back as written");

    for (const char* key : {"axial_force_newtons", "kept_by_preload"}) {
        auto incomplete = train_json;
        incomplete["model"]["initial_state"]["point_to_point_hysteretic_springs"][0].erase(key);
        WriteBytes(train_file, incomplete.dump());
        RequireRefusal<std::invalid_argument>(
            [&] { (void)ReadProjectDocument(train_file, data_root); }, {key},
            "a coupler preload without " + std::string(key));
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 12) {
        std::fprintf(stderr,
                     "usage: verify_vehicle_project_file_reading_and_writing GZ18_VEHICLE "
                     "GZ18_STARTUP_STATE GZ18_CONTACT GZ18_VISUAL_DEFINITION IRW_VEHICLE "
                     "IRW_STARTUP_STATE IRW_CONTACT IRW_VISUAL_DEFINITION WORK_DIRECTORY LINE "
                     "CROSS_SECTION\n");
        return 2;
    }
    try {
        const ReferenceVehicleFiles gz18_files{argv[1], argv[2], argv[3], argv[4]};
        const ReferenceVehicleFiles irw_files{argv[5], argv[6], argv[7], argv[8]};
        const std::filesystem::path work_directory = argv[9];
        const vehicle_project::ProjectTrack track{
            configuration::LoadTrackGeometryRecordFromJsonFile(argv[10]),
            configuration::LoadTrackCrossSectionFromJsonFile(argv[11])};
        const auto line = configuration::BuildTrackGeometry(track.geometry);
        const VehicleProject gz18 = OpenAsTheModelingServiceDoes(gz18_files, track);
        const VehicleProject irw = OpenAsTheModelingServiceDoes(irw_files, track);

        VerifyReferenceVehicleReadBackAsWritten(gz18, gz18_files, line,
                                                FreshDirectory(work_directory, "gz18"));
        VerifyReferenceVehicleReadBackAsWritten(irw, irw_files, line,
                                                FreshDirectory(work_directory, "irw"));
        VerifyUnfinishedProjectsReadBackAsWritten(gz18, irw,
                                                  FreshDirectory(work_directory, "unfinished"));
        VerifyReadingRefusesFaultyDocuments(gz18,
                                            FreshDirectory(work_directory, "faulty_documents"));
        VerifyRoadRecordRoundtrip(FreshDirectory(work_directory, "road_records"));
        VerifyProjectNamesAreIdentifiers(gz18, FreshDirectory(work_directory, "project_names"));
        VerifyFailedWritesLeaveTheDirectoryAsItWas(gz18,
                                                   FreshDirectory(work_directory, "failed_writes"));
        VerifySubsystemDocuments(gz18_files, gz18, FreshDirectory(work_directory, "subsystems"));
        VerifyKeptPreloadComponents(
            gz18_files.vehicle_definition.parent_path().parent_path().parent_path(),
            FreshDirectory(work_directory, "kept_preload"));
        VerifyCouplerPreloads(
            gz18_files.vehicle_definition.parent_path().parent_path().parent_path(),
            FreshDirectory(work_directory, "coupler_preload"));
        VerifyOnlyProjectFilesAreListed(gz18, FreshDirectory(work_directory, "listing"));
        VerifyVisualColors(gz18, FreshDirectory(work_directory, "visual_colors"));
        VerifyVisualDefinitionFilesAreReadStrictly(
            FreshDirectory(work_directory, "visual_definitions"));
        std::puts(
            "vehicle project files: GZ18, IRW and unfinished projects read back as written, "
            "faulty documents, names and writes refused, project files listed");
        return 0;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "vehicle project files: %s\n", error.what());
        return 1;
    }
}
