#include "vehicle_project_json_reading_and_writing.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "simulation_settings_json.h"
#include "track_cross_section_json.h"
#include "track_geometry_record_json_reading_and_writing.h"
#include "vehicle_contact_record_json_reading_and_writing.h"
#include "vehicle_definition_json_reading_and_writing.h"
#include "vehicle_project_initial_state_fields.h"
#include "visual_definition_json.h"

namespace orvd::vehicle_project::internal {
namespace {

using configuration::strict_json::ElementPath;
using configuration::strict_json::Json;
using configuration::strict_json::RequireArray;
using configuration::strict_json::RequireExactKeys;
using configuration::strict_json::RequireFiniteNumber;
using configuration::strict_json::RequireObjectKeys;
using configuration::strict_json::RequireString;

constexpr const char* kGravityKey = "gravitational_acceleration_meters_per_second_squared";

constexpr const char* kRailDatumKey = "rail_profile_vertical_datum";

Json EncodeSpectrum(const ProjectSpectrum& record) {
    Json components = Json::array(), transitions = Json::array();
    for (const auto& c : record.components)
        components.push_back({{"spectrum", ChoiceForSpectrum(c.spectrum).word},
                              {"minimum_wavelength_meters", c.minimum_wavelength_meters},
                              {"maximum_wavelength_meters", c.maximum_wavelength_meters},
                              {"frequency_count", c.frequency_count}});
    for (const auto& t : record.transitions)
        transitions.push_back({{"start_meters", t.start_meters}, {"end_meters", t.end_meters}});
    const auto& grid = record.station_grid;
    const auto& p = record.placement;
    Json result{{"station_grid",
                 {{"start_meters", grid.start_meters},
                  {"end_meters", grid.end_meters},
                  {"spacing_meters", grid.spacing_meters}}},
                {"placement",
                 {{"start_meters", p.start_meters},
                  {"end_meters", p.end_meters},
                  {"fade_in_length_meters", p.fade_in_length_meters},
                  {"fade_out_length_meters", p.fade_out_length_meters}}},
                {"realization_seed", std::to_string(record.realization_seed)},
                {"components", std::move(components)},
                {"transitions", std::move(transitions)}};
    configuration::strict_json::RequireFiniteJsonNumbers(result,
                                                         "$.run.track.irregularity.spectrum");
    return result;
}

ProjectSpectrum DecodeSpectrum(const Json& value, const std::string& path) {
    RequireExactKeys(
        value, path,
        {"station_grid", "placement", "realization_seed", "components", "transitions"});
    const auto number = [](const Json& row, const std::string& at, const char* key) {
        return RequireFiniteNumber(row.at(key), at + "." + key);
    };
    const auto& grid = value.at("station_grid");
    const auto grid_path = path + ".station_grid";
    RequireExactKeys(grid, grid_path, {"start_meters", "end_meters", "spacing_meters"});
    const auto& p = value.at("placement");
    const auto placement_path = path + ".placement";
    RequireExactKeys(
        p, placement_path,
        {"start_meters", "end_meters", "fade_in_length_meters", "fade_out_length_meters"});
    ProjectSpectrum result{
        {number(grid, grid_path, "start_meters"), number(grid, grid_path, "end_meters"),
         number(grid, grid_path, "spacing_meters")},
        {number(p, placement_path, "start_meters"), number(p, placement_path, "end_meters"),
         number(p, placement_path, "fade_in_length_meters"),
         number(p, placement_path, "fade_out_length_meters")},
        ParseRealizationSeed(
            RequireString(value.at("realization_seed"), path + ".realization_seed"),
            path + ".realization_seed"),
        {},
        {}};
    const auto rows = [&](const char* key, auto read) {
        const auto& array = value.at(key);
        const auto at = path + "." + key;
        RequireArray(array, at);
        for (std::size_t i = 0; i < array.size(); ++i)
            read(array[i], ElementPath(at, i));
    };
    rows("components", [&](const auto& c, const auto& at) {
        RequireExactKeys(c, at,
                         {"spectrum", "minimum_wavelength_meters", "maximum_wavelength_meters",
                          "frequency_count"});
        result.components.push_back(
            {SpectrumFromWord(RequireString(c.at("spectrum"), at + ".spectrum"), at + ".spectrum"),
             number(c, at, "minimum_wavelength_meters"), number(c, at, "maximum_wavelength_meters"),
             configuration::strict_json::RequireIndex(c.at("frequency_count"),
                                                      at + ".frequency_count")});
    });
    rows("transitions", [&](const auto& t, const auto& at) {
        RequireExactKeys(t, at, {"start_meters", "end_meters"});
        result.transitions.push_back({number(t, at, "start_meters"), number(t, at, "end_meters")});
    });
    return result;
}

Json EncodeIrregularity(const ProjectIrregularity& source) {
    if (const auto* lib = std::get_if<LibraryIrregularity>(&source))
        return {{"library_identifier", lib->identifier}};
    if (const auto* imported = std::get_if<ImportedIrregularity>(&source))
        return {{"manifest_path", imported->manifest_path.generic_string()}};
    if (const auto* spectrum = std::get_if<ProjectSpectrum>(&source))
        return {{"spectrum", EncodeSpectrum(*spectrum)}};
    return nullptr;
}
ProjectIrregularity DecodeIrregularity(const Json& value) {
    constexpr auto path = "$.run.track.irregularity";
    if (value.is_null())
        return {};
    if (value.contains("library_identifier")) {
        RequireExactKeys(value, path, {"library_identifier"});
        return LibraryIrregularity{configuration::strict_json::RequireIdentifier(
            value.at("library_identifier"), "$.run.track.irregularity.library_identifier",
            "track irregularity identifier")};
    }
    if (value.contains("spectrum")) {
        RequireExactKeys(value, path, {"spectrum"});
        return DecodeSpectrum(value.at("spectrum"), std::string(path) + ".spectrum");
    }
    RequireExactKeys(value, path, {"manifest_path"});
    return ImportedIrregularity{
        RequireString(value.at("manifest_path"), "$.run.track.irregularity.manifest_path")};
}

Json EncodeValue(double value) {
    return value;
}
Json EncodeValue(const std::string& value) {
    return value;
}
Json EncodeValue(bool value) {
    return value;
}

Json EncodeValue(const Eigen::Vector3d& value) {
    return {{"x", value.x()}, {"y", value.y()}, {"z", value.z()}};
}

Json EncodeValue(const Eigen::Quaterniond& value) {
    return {{"w", value.w()}, {"x", value.x()}, {"y", value.y()}, {"z", value.z()}};
}

// Null when there is none.
Json EncodeValue(const std::array<bool, 3>& axes) {
    Json names;
    for (std::size_t axis = 0; axis < axes.size(); ++axis)
        if (axes[axis]) names.push_back(kAxisNames[axis]);
    return names;
}

void DecodeValue(const Json& value, const std::string& path, double& out) {
    out = RequireFiniteNumber(value, path);
}
void DecodeValue(const Json& value, const std::string& path, std::string& out) {
    out = RequireString(value, path);
}
void DecodeValue(const Json& value, const std::string& path, bool& out) {
    out = configuration::strict_json::RequireBool(value, path);
}
void DecodeValue(const Json& value, const std::string& path, Eigen::Vector3d& out) {
    out = configuration::strict_json::RequireFiniteVector3(value, path);
}
void DecodeValue(const Json& value, const std::string& path, Eigen::Quaterniond& out) {
    RequireExactKeys(value, path, {"w", "x", "y", "z"});
    out = Eigen::Quaterniond(RequireFiniteNumber(value.at("w"), path + ".w"),
                             RequireFiniteNumber(value.at("x"), path + ".x"),
                             RequireFiniteNumber(value.at("y"), path + ".y"),
                             RequireFiniteNumber(value.at("z"), path + ".z"));
}

void DecodeValue(const Json& value, const std::string& path, std::array<bool, 3>& out) {
    out = DecodeAxes(value, path);
}

Json EncodeGroups(const std::vector<ElementGroup>& groups) {
    Json encoded = Json::array();
    for (const ElementGroup& group : groups) {
        Json members = Json::array();
        for (const ElementReference& member : group.members) {
            members.push_back(
                {{"kind", std::string(ElementKindWord(member.kind))}, {"name", member.name}});
        }
        encoded.push_back({{"name", group.name},
                           {"members", std::move(members)},
                           {"subgroups", EncodeGroups(group.subgroups)}});
    }
    return encoded;
}

ElementReference DecodeGroupMember(const Json& value, const std::string& path) {
    RequireExactKeys(value, path, {"kind", "name"});
    const std::optional<ElementKind> kind =
        FindElementKindWrittenAs(RequireString(value.at("kind"), path + ".kind"));
    if (!kind.has_value()) {
        configuration::strict_json::ThrowExpected(path + ".kind", "an element kind word");
    }
    return {*kind, RequireString(value.at("name"), path + ".name")};
}

std::vector<ElementGroup> DecodeGroups(const Json& value, const std::string& path) {
    RequireArray(value, path);
    std::vector<ElementGroup> groups;
    for (std::size_t index = 0; index < value.size(); ++index) {
        const Json& group = value[index];
        const std::string group_path = ElementPath(path, index);
        RequireExactKeys(group, group_path, {"name", "members", "subgroups"});
        const Json& members = group.at("members");
        const std::string members_path = group_path + ".members";
        RequireArray(members, members_path);
        std::vector<ElementReference> decoded_members;
        for (std::size_t member = 0; member < members.size(); ++member) {
            decoded_members.push_back(
                DecodeGroupMember(members[member], ElementPath(members_path, member)));
        }
        groups.push_back(
            {.name = RequireString(group.at("name"), group_path + ".name"),
             .members = std::move(decoded_members),
             .subgroups = DecodeGroups(group.at("subgroups"), group_path + ".subgroups")});
    }
    return groups;
}

Json EncodeInitialState(const ProjectInitialState& state) {
    Json encoded{{"reference_frame",
                  state.reference_frame == InitialStateReferenceFrame::kTrack ? "track" : "world"}};
    VisitInitialRecordKinds([&]<typename Kind>(Kind) {
        Json rows = Json::array();
        for (const auto& row : state.*Kind::kInitialRecords) {
            rows.push_back(std::apply(
                [&](auto... field) { return Json{{field.key, EncodeValue(row.*field.member)}...}; },
                InitialFields(std::type_identity<typename Kind::InitialRecord>{})));
            std::erase_if(rows.back().get_ref<Json::object_t&>(),
                          [](const auto& field) { return field.second.is_null(); });
        }
        encoded[Kind::kInitialRecordsKey] = std::move(rows);
    });
    configuration::strict_json::RequireFiniteJsonNumbers(encoded, "$.model.initial_state");
    return encoded;
}

ProjectInitialState DecodeInitialState(const Json& state, const std::string& path) {
    std::vector<std::string_view> keys{"reference_frame"};
    VisitInitialRecordKinds([&]<typename Kind>(Kind) { keys.push_back(Kind::kInitialRecordsKey); });
    RequireExactKeys(state, path, keys);
    ProjectInitialState initial;
    const auto frame = RequireString(state.at("reference_frame"), path + ".reference_frame");
    if (frame == "track")
        initial.reference_frame = InitialStateReferenceFrame::kTrack;
    else if (frame == "world")
        initial.reference_frame = InitialStateReferenceFrame::kWorld;
    else
        configuration::strict_json::ThrowExpected(path + ".reference_frame", "'track' or 'world'");
    VisitInitialRecordKinds([&]<typename Kind>(Kind) {
        const auto& rows = state.at(Kind::kInitialRecordsKey);
        const std::string family_path = path + "." + Kind::kInitialRecordsKey;
        RequireArray(rows, family_path);
        auto& records = initial.*Kind::kInitialRecords;
        for (std::size_t i = 0; i < rows.size(); ++i) {
            auto& record = records.emplace_back();
            const std::string row_path = ElementPath(family_path, i);
            std::apply(
                [&](auto... field) {
                    std::vector<std::string_view> required;
                    ((field.optional ? void() : required.push_back(field.key)), ...);
                    RequireObjectKeys(rows[i], row_path,
                                      std::array<std::string_view, sizeof...(field)>{field.key...},
                                      required);
                    ((rows[i].contains(field.key)
                          ? DecodeValue(rows[i].at(field.key), row_path + "." + field.key,
                                        record.*field.member)
                          : void()),
                     ...);
                },
                InitialFields(std::type_identity<typename Kind::InitialRecord>{}));
        }
    });
    return initial;
}

}  // namespace

std::array<bool, 3> DecodeAxes(const Json& value, const std::string& path) {
    RequireArray(value, path);
    std::array<bool, 3> axes{};
    for (std::size_t i = 0; i < value.size(); ++i) {
        const auto axis = std::ranges::find(kAxisNames, value[i]) - kAxisNames.begin();
        if (axis == std::ssize(kAxisNames) || std::exchange(axes[axis], true))
            configuration::strict_json::ThrowExpected(ElementPath(path, i),
                                                      "'x', 'y' or 'z', each at most once");
    }
    return axes;
}

Json EncodeSubsystemDefinition(const SubsystemDefinition& model) {
    return {
        {"vehicle_definition", configuration::internal::EncodeVehicleDefinitionToJson(
                                   model.vehicle_definition, "$.model.vehicle_definition")},
        {"wheel_rail_contact_declaration",
         model.wheel_rail_contact_declaration
             ? configuration::internal::EncodeContactDeclaration(
                   *model.wheel_rail_contact_declaration, "$.model.wheel_rail_contact_declaration")
             : Json(nullptr)},
        {"visual_definition",
         model.visual_definition
             ? EncodeVisualDefinition(*model.visual_definition, "$.model.visual_definition")
             : Json(nullptr)},
        {"initial_state",
         model.initial_state ? EncodeInitialState(*model.initial_state) : Json(nullptr)},
        {"element_groups", EncodeGroups(model.element_groups)},
        {"subsystems", Json::array()}};
}

SubsystemDefinition DecodeSubsystemDefinition(const Json& model,
                                              const configuration::ResolvedStartupState* startup,
                                              const std::filesystem::path& mechanical_file) {
    RequireExactKeys(model, "$.model",
                     {"vehicle_definition", "wheel_rail_contact_declaration", "visual_definition",
                      "initial_state", "element_groups", "subsystems"});
    RequireArray(model.at("subsystems"), "$.model.subsystems");
    SubsystemDefinition definition{
        .vehicle_definition = configuration::internal::DecodeVehicleDefinitionFromJson(
            model.at("vehicle_definition"), "$.model.vehicle_definition", mechanical_file),
        .wheel_rail_contact_declaration = std::nullopt,
        .visual_definition = std::nullopt,
        .initial_state = std::nullopt,
        .element_groups = DecodeGroups(model.at("element_groups"), "$.model.element_groups"),
        .subsystems = {}};
    if (const auto& value = model.at("wheel_rail_contact_declaration"); !value.is_null())
        definition.wheel_rail_contact_declaration = configuration::internal::DecodeContactDeclaration(
            value, "$.model.wheel_rail_contact_declaration");
    if (const auto& value = model.at("visual_definition"); !value.is_null())
        definition.visual_definition = DecodeVisualDefinition(value, "$.model.visual_definition");
    if (startup) {
        std::span<const configuration::VehicleContactCarrierDeclaration> carriers;
        if (definition.wheel_rail_contact_declaration)
            carriers = definition.wheel_rail_contact_declaration->carriers;
        definition.initial_state =
            ProjectInitialState::FromResolvedStartup(definition.vehicle_definition, carriers, *startup);
    } else if (const auto& value = model.at("initial_state"); !value.is_null()) {
        definition.initial_state = DecodeInitialState(value, "$.model.initial_state");
    }
    return definition;
}

Json EncodeProjectRunSettings(const ProjectRunSettings& run) {
    Json contact = nullptr;
    if (const auto& settings = run.wheel_rail_contact) {
        const auto& datum = settings->rail_profile_vertical_datum;
        contact = {{"parameters",
                    configuration::internal::EncodeContactParameters(
                        settings->wheel, settings->computation, "$.run.wheel_rail_contact.parameters")},
                   {kRailDatumKey,
                    {{"rail_profile_identifier", datum.rail_profile_identifier},
                     {"offset_meters", datum.offset_meters}}}};
        configuration::strict_json::RequireFiniteJsonNumbers(
            contact.at(kRailDatumKey), "$.run.wheel_rail_contact.rail_profile_vertical_datum");
    }
    Json gravity = run.gravitational_acceleration_meters_per_second_squared;
    configuration::strict_json::RequireFiniteJsonNumbers(gravity,
                                                         std::string("$.run.") + kGravityKey);
    return {
        {kGravityKey, std::move(gravity)},
        {"load_condition_identifier", run.load_condition_identifier},
        {"track",
         run.track
             ? Json{{"geometry", configuration::internal::EncodeTrackGeometryRecordToJson(
                                     run.track->geometry, "$.run.track.geometry")},
                    {"cross_section", configuration::internal::EncodeTrackCrossSection(
                                          run.track->cross_section, "$.run.track.cross_section")},
                    {"irregularity", EncodeIrregularity(run.track->irregularity)}}
             : Json(nullptr)},
        {"wheel_rail_contact", std::move(contact)},
        {"simulation",
         configuration::internal::EncodeSimulationSettings(run.simulation, "$.run.simulation")}};
}

ProjectContactSettings DecodeProjectContactSettings(const Json& value) {
    RequireExactKeys(value, "$.run.wheel_rail_contact", {"parameters", kRailDatumKey});
    const auto& parameters = value.at("parameters");
    RequireExactKeys(parameters, "$.run.wheel_rail_contact.parameters", {"wheel", "computation"});
    const auto& datum = value.at(kRailDatumKey);
    const std::string at = "$.run.wheel_rail_contact.rail_profile_vertical_datum";
    RequireExactKeys(datum, at, {"rail_profile_identifier", "offset_meters"});
    return {
        configuration::internal::DecodeProjectWheel(parameters.at("wheel"),
                                                    "$.run.wheel_rail_contact.parameters.wheel"),
        configuration::internal::DecodeContactComputation(
            parameters.at("computation"), "$.run.wheel_rail_contact.parameters.computation"),
        {RequireString(datum.at("rail_profile_identifier"), at + ".rail_profile_identifier"),
         RequireFiniteNumber(datum.at("offset_meters"), at + ".offset_meters")}};
}

ProjectRunSettings DecodeProjectRunSettings(const Json& run) {
    RequireExactKeys(run, "$.run", {kGravityKey, "load_condition_identifier", "track",
                                    "wheel_rail_contact", "simulation"});
    ProjectRunSettings settings{
        .gravitational_acceleration_meters_per_second_squared =
            RequireFiniteNumber(run.at(kGravityKey), std::string("$.run.") + kGravityKey),
        .load_condition_identifier =
            RequireString(run.at("load_condition_identifier"), "$.run.load_condition_identifier"),
        .track = std::nullopt,
        .wheel_rail_contact = std::nullopt,
        .simulation = configuration::internal::DecodeSimulationSettings(run.at("simulation"),
                                                                        "$.run.simulation")};
    if (const auto& value = run.at("track"); !value.is_null()) {
        RequireExactKeys(value, "$.run.track", {"geometry", "cross_section", "irregularity"});
        settings.track = ProjectTrack{configuration::internal::DecodeTrackGeometryRecordFromJson(
                                          value.at("geometry"), "$.run.track.geometry"),
                                      configuration::internal::DecodeTrackCrossSection(
                                          value.at("cross_section"), "$.run.track.cross_section"),
                                      DecodeIrregularity(value.at("irregularity"))};
    }
    if (!run.at("wheel_rail_contact").is_null())
        settings.wheel_rail_contact = DecodeProjectContactSettings(run.at("wheel_rail_contact"));
    return settings;
}

}  // namespace orvd::vehicle_project::internal
