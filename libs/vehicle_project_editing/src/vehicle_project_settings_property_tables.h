#pragma once

#include <array>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/wheel_rail_contact/kalker_coefficient_table.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"
#include "vehicle_project_element_property_tables.h"

// What every member of every settings record is: the settings' counterpart of
// the element tables (vehicle_project_element_property_tables.h), and the one
// place that knows.
//
// For every ProjectSettings, SettingsRecords<settings> states the record the
// settings are, where the project keeps it, the word the modelling service
// writes the settings as and how a diagnostic names them. Each of those
// records has a table listing its members in declaration order, a member of a
// record it holds in that record's place, each under its own name, prefixed
// for a held record's member with the holding member's name and a dot. A
// member is read-only or editable, and states what it holds by its type: a
// number, a number absent until it is stated, a count, a text, a path read as
// text, or a token standing for an enumeration's value.
//
// Reading walks a table in its order; assigning finds one property in it.

namespace orvd::vehicle_project_editing::internal {

// How a rail profile's origin is placed, and what the contact computation
// does outside the creep coefficient table: the words the contact record
// file writes them as (libs/configuration's contact record JSON), which the
// kernel exports no list of.
inline constexpr ValueTokens<wheel_rail_contact::RailProfileOriginMode, 2>
    kRailProfileOriginModeTokens{
        .choices = TokenChoices(std::to_array<TitledChoice>({
            {"track_station", {"Track station", "线路里程"}},
            {"profile_coordinate", {"Profile coordinate", "型面坐标"}},
        })),
        .values = {wheel_rail_contact::RailProfileOriginMode::kTrackStation,
                   wheel_rail_contact::RailProfileOriginMode::kProfileCoordinate}};

inline constexpr ValueTokens<wheel_rail_contact::OutsideTableRule, 2> kOutsideTableRuleTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"refuse", {"Reject", "拒绝表外值"}},
        {"asymptotic", {"Asymptotic", "渐近计算"}},
    })),
    .values = {wheel_rail_contact::OutsideTableRule::kRefuse,
               wheel_rail_contact::OutsideTableRule::kAsymptotic}};

inline constexpr ValueTokens<vehicle_project::InitialStateReferenceFrame, 2> kInitialFrameTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"world", {"World", "世界"}},
        {"track", {"Track", "轨道"}},
    })),
    .values = {vehicle_project::InitialStateReferenceFrame::kWorld,
               vehicle_project::InitialStateReferenceFrame::kTrack}};

// A member of a settings record, or of a record it holds, reached from the
// settings record whether that is seen as const or as mutable.
template <typename Record, typename Value>
struct SettingsRecordMember {
    const Value& (*in_const)(const Record& record);
    void (*write)(Record& record, const Value& value);
};

// Empty until supplied. A stated value uses the configuration identifier syntax.
template <typename Record>
struct SettingsIdentifierMember : SettingsRecordMember<Record, std::string> {};

template <typename Record, typename Value>
struct DerivedSettingsMember {
    Value (*in_const)(const Record&);
};

// Full-width decimal text on the editing protocol.
template <typename Record>
struct SettingsSeedMember : SettingsRecordMember<Record, std::uint64_t> {};

// A member holding the value one of `tokens` stands for.
template <typename Record, typename Value, typename Access = SettingsRecordMember<Record, Value>>
struct SettingsTokenMember {
    Access member;
    std::span<const std::string_view> tokens;
    std::span<const PropertyTitle> titles;
    std::span<const Value> values;
};

template <typename Record, typename Value>
struct SettingsSelection {
    Value (*in_const)(const Record&);
    bool (*write)(Record&, const Value&);
};

// What a read-only member holds.
template <typename Record>
using ReadOnlySettingsMember = std::variant<
    SettingsRecordMember<Record, double>, SettingsRecordMember<Record, std::size_t>,
    SettingsRecordMember<Record, std::string>, DerivedSettingsMember<Record, std::string>,
    SettingsRecordMember<Record, std::filesystem::path>,
    SettingsTokenMember<Record, vehicle_project::InitialStateReferenceFrame,
                        DerivedSettingsMember<Record, vehicle_project::InitialStateReferenceFrame>>,
    SettingsTokenMember<Record, wheel_rail_contact::OutsideTableRule>>;

// Computed settings that have a textual edit representation or select a variant.
template <typename Record, typename Value>
struct ConvertedSettingsMember {
    Value (*in_const)(const Record&);
    void (*write)(Record&, const Value&);
};

// What an editable member holds.
template <typename Record>
using EditableSettingsMember = std::variant<
    SettingsRecordMember<Record, double>, SettingsRecordMember<Record, std::optional<double>>,
    SettingsIdentifierMember<Record>, SettingsSeedMember<Record>,
    SettingsTokenMember<Record, wheel_rail_contact::RailProfileOriginMode>,
    ConvertedSettingsMember<Record, std::string>,
    SettingsTokenMember<Record, std::string_view, SettingsSelection<Record, std::string_view>>>;

// One property: a member of the settings record and its name.
template <typename Record>
struct SettingsRecordProperty {
    std::string_view name;
    PropertyTitle title;
    std::variant<ReadOnlySettingsMember<Record>, EditableSettingsMember<Record>> member;
    bool (*available)(const Record&) = [](const Record&) { return true; };
    // A conditional section supplies its title only when the field applies to the project.
    std::optional<Title> (*section_if_applicable)(const vehicle_project::VehicleProject&){};

    [[nodiscard]] constexpr bool editable() const {
        return std::holds_alternative<EditableSettingsMember<Record>>(member);
    }
};

// The class whose member `MemberPointer` points to.
template <typename MemberPointer>
struct ClassOfMember;

template <typename Class, typename Member>
struct ClassOfMember<Member Class::*> {
    using Type = Class;
};

// The member reached from `record` by `first` and then by each of `rest`,
// sharing the record's constness.
template <auto first, auto... rest>
constexpr auto& ReachMember(auto& record) {
    if constexpr (sizeof...(rest) == 0) {
        return std::invoke(first, record);
    } else {
        return ReachMember<rest...>(std::invoke(first, record));
    }
}

// The member of a settings record that ReachMember reaches.
template <auto first, auto... rest>
constexpr auto SettingsMember() {
    using Record = typename ClassOfMember<decltype(first)>::Type;
    using Value =
        std::remove_cvref_t<decltype(ReachMember<first, rest...>(std::declval<Record&>()))>;
    return SettingsRecordMember<Record, Value>{
        [](const Record& record) -> const Value& { return ReachMember<first, rest...>(record); },
        [](Record& record, const Value& value) { ReachMember<first, rest...>(record) = value; }};
}

template <template <typename, typename> class Access, typename Record, typename Value,
          std::size_t count>
constexpr auto SettingsToken(Access<Record, Value> member,
                             const ValueTokens<Value, count>& tokens) {
    return SettingsTokenMember<Record, Value, Access<Record, Value>>{
        member, tokens.choices.tokens, tokens.choices.titles, tokens.values};
}

// Every member of each settings record, in declaration order.

constexpr auto PropertiesOfSettingsRecord(std::type_identity<vehicle_project::VehicleProject>) {
    using Record = vehicle_project::VehicleProject;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"gravitational_acceleration_meters_per_second_squared",
         {"Gravitational acceleration", "重力加速度"},
         EditableSettingsMember<Record>(
             SettingsMember<&Record::gravitational_acceleration_meters_per_second_squared>())},
    });
}

constexpr auto PropertiesOfSettingsRecord(
    std::type_identity<vehicle_project::ProjectIrregularity>) {
    using Record = vehicle_project::ProjectIrregularity;
    return std::to_array<SettingsRecordProperty<Record>>(
        {{"source",
          {"Source", "来源"},
          ReadOnlySettingsMember<Record>(
              DerivedSettingsMember<Record, std::string>{[](const Record& source) -> std::string {
                  if (const auto* library =
                          std::get_if<vehicle_project::LibraryIrregularity>(&source))
                      return library->identifier;
                  if (const auto* file =
                          std::get_if<vehicle_project::ImportedIrregularity>(&source))
                      return file->manifest_path.generic_string();
                  if (std::holds_alternative<vehicle_project::ProjectSpectrum>(source))
                      return "Spectrum · 按谱生成";
                  return {};
              }})}});
}

constexpr auto PropertiesOfSettingsRecord(std::type_identity<vehicle_project::ProjectSpectrum>) {
    using Record = vehicle_project::ProjectSpectrum;
    using Grid = track_irregularity::TrackStationGridSpec;
    using Placement = track_irregularity::TrackIrregularityPlacementSpec;
    using Member = EditableSettingsMember<Record>;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"station_grid.start_meters",
         {"Sampling start", "采样起点"},
         Member(SettingsMember<&Record::station_grid, &Grid::start_meters>())},
        {"station_grid.end_meters",
         {"Sampling end", "采样终点"},
         Member(SettingsMember<&Record::station_grid, &Grid::end_meters>())},
        {"station_grid.spacing_meters",
         {"Sample spacing", "采样间距"},
         Member(SettingsMember<&Record::station_grid, &Grid::spacing_meters>())},
        {"placement.start_meters",
         {"Excitation start", "激励起点"},
         Member(SettingsMember<&Record::placement, &Placement::start_meters>())},
        {"placement.end_meters",
         {"Excitation end", "激励终点"},
         Member(SettingsMember<&Record::placement, &Placement::end_meters>())},
        {"placement.fade_in_length_meters",
         {"Fade-in length", "渐入长度"},
         Member(SettingsMember<&Record::placement, &Placement::fade_in_length_meters>())},
        {"placement.fade_out_length_meters",
         {"Fade-out length", "渐出长度"},
         Member(SettingsMember<&Record::placement, &Placement::fade_out_length_meters>())},
        {"realization_seed",
         {"Random seed", "随机种子"},
         Member(SettingsSeedMember<Record>{SettingsMember<&Record::realization_seed>()})},
    });
}

constexpr auto PropertiesOfSettingsRecord(std::type_identity<vehicle_project::ProjectTrack>) {
    using Record = vehicle_project::ProjectTrack;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"vehicle_layout_reference_track_station_meters",
         {"Track station", "线路里程"},
         EditableSettingsMember<Record>(
             SettingsMember<&Record::vehicle_layout_reference_track_station_meters>())},
    });
}

constexpr auto PropertiesOfSettingsRecord(std::type_identity<configuration::TrackGeometryRecord>) {
    using Record = configuration::TrackGeometryRecord;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"start_track_station_meters",
         {"Start station", "起点里程"},
         EditableSettingsMember<Record>(SettingsMember<&Record::start_track_station_meters>())},
        {"station_node_spacing_meters",
         {"Station node spacing", "站位节点间距"},
         EditableSettingsMember<Record>(SettingsMember<&Record::station_node_spacing_meters>())},
        {"superelevation_reference_baselength_meters",
         {"Superelevation reference baselength", "超高参考基长"},
         EditableSettingsMember<Record>(
             SettingsMember<&Record::superelevation_reference_baselength_meters>())},
    });
}

constexpr auto PropertiesOfSettingsRecord(std::type_identity<configuration::VehicleDefinition>) {
    using Record = configuration::VehicleDefinition;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"vehicle_name",
         {"Model name", "模型名称"},
         ReadOnlySettingsMember<Record>(SettingsMember<&Record::vehicle_name>())},
        {"mechanical_definition_identifier",
         {"Mechanical definition identifier", "力学定义标识"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::mechanical_definition_identifier>())},
    });
}

constexpr auto PropertiesOfSettingsRecord(
    std::type_identity<configuration::VehicleWheelContactConfiguration>) {
    using Record = configuration::VehicleWheelContactConfiguration;
    using Profile = configuration::ContactProfileReference;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"profile.profile_identifier",
         {"Profile identifier", "型面标识"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::profile, &Profile::profile_identifier>())},
        {"profile.profile_path",
         {"Profile file", "型面文件"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::profile, &Profile::profile_path>())},
        {"nominal_rolling_radius_meters",
         {"Nominal rolling radius", "名义滚动半径"},
         EditableSettingsMember<Record>(SettingsMember<&Record::nominal_rolling_radius_meters>())},
        {"wheel_lateral_datum_magnitude_meters",
         {"Lateral wheel datum distance", "车轮横向基准距离"},
         EditableSettingsMember<Record>(
             SettingsMember<&Record::wheel_lateral_datum_magnitude_meters>())},
    });
}

constexpr auto PropertiesOfSettingsRecord(std::type_identity<configuration::TrackCrossSection>) {
    using Record = configuration::TrackCrossSection;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"rail_profile.profile_identifier",
         {"Rail profile", "钢轨廓形"},
         ReadOnlySettingsMember<Record>(DerivedSettingsMember<Record, std::string>{
             [](const Record& section) { return section.rail_profile.identifier(); }})},
        {"track_gauge_meters",
         {"Track gauge", "轨距"},
         EditableSettingsMember<Record>(SettingsMember<&Record::track_gauge_meters>())},
        {"gauge_measuring_depth_meters",
         {"Gauge measuring depth", "轨距测量深度"},
         EditableSettingsMember<Record>(SettingsMember<&Record::gauge_measuring_depth_meters>())},
        {"rail_cant_radians",
         {"Rail cant", "轨底坡"},
         EditableSettingsMember<Record>(SettingsRecordMember<Record, double>{
             [](const Record& section) -> const double& { return section.pose_rail_cant_radians; },
             [](Record& section, const double& angle) {
                 section.pose_rail_cant_radians = section.geometry_rail_cant_radians = angle;
             }})},
    });
}

constexpr auto PropertiesOfSettingsRecord(
    std::type_identity<configuration::VehicleContactComputationSettings>) {
    using Record = configuration::VehicleContactComputationSettings;
    using Material = wheel_rail_contact::ContactMaterial;
    using Geometry = configuration::VehicleContactGeometrySettings;
    using Normal = configuration::VehicleNormalContactSettings;
    using Creepage = wheel_rail_contact::CreepageConfiguration;
    using Friction = wheel_rail_contact::FrictionLaw;
    using Tangential = configuration::VehicleTangentialContactSettings;
    using Preprocessing = wheel_rail_contact::WheelProfilePreprocessingConfiguration;
    return std::to_array<SettingsRecordProperty<Record>>({
        {"contact_strategy_identifier",
         {"Contact strategy", "接触策略"},
         ReadOnlySettingsMember<Record>(SettingsMember<&Record::contact_strategy_identifier>())},
        {"profile_origin_mode",
         {"Profile origin", "型面原点定位方式"},
         EditableSettingsMember<Record>(SettingsToken(
             SettingsMember<&Record::profile_origin_mode>(), kRailProfileOriginModeTokens))},
        {"material.youngs_modulus_pascals",
         {"Young’s modulus", "杨氏模量"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::material, &Material::youngs_modulus_pascals>())},
        {"material.poisson_ratio",
         {"Poisson’s ratio", "泊松比"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::material, &Material::poisson_ratio>())},
        {"geometry.envelope_bin_width_meters",
         {"Envelope bin width", "包络分箱宽度"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::geometry, &Geometry::envelope_bin_width_meters>())},
        {"geometry.outline_sample_count",
         {"Outline sample count", "轮廓采样点数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::geometry, &Geometry::outline_sample_count>())},
        {"geometry.contact_gap_epsilon_meters",
         {"Contact gap tolerance", "接触间隙容差"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::geometry, &Geometry::contact_gap_epsilon_meters>())},
        {"geometry.island_merge_gap_tolerance_meters",
         {"Contact island merging tolerance", "接触区域合并间隙容差"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::geometry, &Geometry::island_merge_gap_tolerance_meters>())},
        {"geometry.island_quadrature_stations",
         {"Integration stations per contact island", "每个接触区域的积分站数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::geometry, &Geometry::island_quadrature_stations>())},
        {"normal.penetration_equivalence_factor",
         {"Equivalent penetration factor", "等效压入系数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::normal, &Normal::penetration_equivalence_factor>())},
        {"normal.reference_damping_newton_seconds_per_meter",
         {"Reference normal damping", "法向参考阻尼"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::normal,
                            &Normal::reference_damping_newton_seconds_per_meter>())},
        {"normal.reference_stiffness_newtons_per_meter",
         {"Reference normal stiffness", "法向参考刚度"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::normal, &Normal::reference_stiffness_newtons_per_meter>())},
        {"normal.damping_activation_penetration_meters",
         {"Damping activation penetration", "阻尼激活压入量"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::normal, &Normal::damping_activation_penetration_meters>())},
        {"creepage.minimum_reference_speed_meters_per_second",
         {"Minimum creepage reference speed", "蠕滑率最小参考速度"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::creepage,
                            &Creepage::minimum_reference_speed_meters_per_second>())},
        {"friction.static_coefficient",
         {"Static friction coefficient", "静摩擦系数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::friction, &Friction::static_coefficient>())},
        {"friction.limiting_fraction",
         {"Limiting friction fraction", "极限摩擦系数比"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::friction, &Friction::limiting_fraction>())},
        {"friction.decay_per_meter_per_second",
         {"Friction decay rate with speed", "摩擦系数随速度衰减率"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::friction, &Friction::decay_per_meter_per_second>())},
        {"friction.minimum_reference_speed_meters_per_second",
         {"Minimum friction reference speed", "摩擦最小参考速度"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::friction,
                            &Friction::minimum_reference_speed_meters_per_second>())},
        {"tangential.longitudinal_cells",
         {"Longitudinal cells", "纵向网格数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::tangential, &Tangential::longitudinal_cells>())},
        {"tangential.lateral_strips",
         {"Lateral strips", "横向条带数"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::tangential, &Tangential::lateral_strips>())},
        {"tangential.refinement_width",
         {"Refinement width", "加密宽度"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::tangential, &Tangential::refinement_width>())},
        {"creep_coefficients_outside_table",
         {"Creep coefficients outside the table", "表外蠕滑系数处理"},
         ReadOnlySettingsMember<Record>(
             SettingsToken(SettingsMember<&Record::creep_coefficients_outside_table>(),
                           kOutsideTableRuleTokens))},
        {"wheel_profile_preprocessing.equal_arc_length_rescan_step_meters",
         {"Wheel profile resampling step", "车轮型面等弧长重采样步长"},
         ReadOnlySettingsMember<Record>(
             SettingsMember<&Record::wheel_profile_preprocessing,
                            &Preprocessing::equal_arc_length_rescan_step_meters>())},
    });
}

template <ProjectSettings settings>
struct SettingsRecords;

// Each RecordIn() returns a pointer to the settings' record in the project,
// sharing its constness. It is never null for settings the project always
// holds; for the wheel, the rail and the contact computation it is null while
// the project has no contact record. The layout zero requires a track.

template <>
struct SettingsRecords<ProjectSettings::kSimulationSettings> {
    using Record = configuration::SimulationSettings;
    static constexpr std::string_view kSettingsWord = "simulation_settings";
    static constexpr std::string_view kSettingsDescription = "simulation settings";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return &project.simulation;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kGravity> {
    using Record = vehicle_project::VehicleProject;
    static constexpr std::string_view kSettingsWord = "gravity";
    static constexpr std::string_view kSettingsDescription = "gravity";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return &project;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kVehicleIdentity> {
    using Record = configuration::VehicleDefinition;
    static constexpr std::string_view kSettingsWord = "vehicle_identity";
    static constexpr std::string_view kSettingsDescription = "vehicle identity";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return &project.vehicle_definition;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kInitialConditions> {
    using Record = vehicle_project::VehicleProject;
    static constexpr std::string_view kSettingsWord = "initial_conditions";
    static constexpr std::string_view kSettingsDescription = "initial conditions";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return &project;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kVehicleLayoutZero> {
    using Record = vehicle_project::ProjectTrack;
    static constexpr std::string_view kSettingsWord = "vehicle_layout_zero";
    static constexpr std::string_view kSettingsDescription = "vehicle layout zero";
    static constexpr std::string_view kRequiredRecord = "track";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.track ? &*project.track : nullptr;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kWheel> {
    using Record = configuration::VehicleWheelContactConfiguration;
    static constexpr std::string_view kSettingsWord = "wheel";
    static constexpr std::string_view kSettingsDescription = "wheel settings";
    static constexpr std::string_view kRequiredRecord = "wheel-rail contact record";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.contact_record ? &project.contact_record->definition.wheel : nullptr;
    }
};

struct IrregularitySettings {
    using Record = vehicle_project::ProjectIrregularity;
    static constexpr std::string_view kRequiredRecord = "track";
    static constexpr std::string_view kSettingsDescription = "track irregularity";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.track ? &project.track->irregularity : nullptr;
    }
};
template <>
struct SettingsRecords<ProjectSettings::kIrregularity> : IrregularitySettings {
    static constexpr std::string_view kSettingsWord = "track_irregularity";
};
template <>
struct SettingsRecords<ProjectSettings::kSpectrumParameters> {
    using Record = vehicle_project::ProjectSpectrum;
    static constexpr std::string_view kSettingsWord = "spectrum_parameters";
    static constexpr std::string_view kSettingsDescription = "spectrum parameters";
    static constexpr std::string_view kRequiredRecord = "a spectrum source";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.track ? std::get_if<Record>(&project.track->irregularity) : nullptr;
    }
};
template <>
struct SettingsRecords<ProjectSettings::kAlignment> : IrregularitySettings {
    static constexpr std::string_view kSettingsWord = "alignment";
};
template <>
struct SettingsRecords<ProjectSettings::kLevel> : IrregularitySettings {
    static constexpr std::string_view kSettingsWord = "longitudinal_level";
};
template <>
struct SettingsRecords<ProjectSettings::kGaugeNarrowing> : IrregularitySettings {
    static constexpr std::string_view kSettingsWord = "gauge_narrowing";
};
template <>
struct SettingsRecords<ProjectSettings::kTrackRoll> : IrregularitySettings {
    static constexpr std::string_view kSettingsWord = "track_roll";
};

template <>
struct SettingsRecords<ProjectSettings::kTrackCrossSection> {
    using Record = configuration::TrackCrossSection;
    static constexpr std::string_view kSettingsWord = "track_cross_section";
    static constexpr std::string_view kSettingsDescription = "track cross section";
    static constexpr std::string_view kRequiredRecord = "track";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.track ? &project.track->cross_section : nullptr;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kTrackGeometry> {
    using Record = configuration::TrackGeometryRecord;
    static constexpr std::string_view kSettingsWord = "track_geometry";
    static constexpr std::string_view kSettingsDescription = "line geometry parameters";
    static constexpr std::string_view kRequiredRecord = "track";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.track ? &project.track->geometry : nullptr;
    }
};

template <>
struct SettingsRecords<ProjectSettings::kContactComputation> {
    using Record = configuration::VehicleContactComputationSettings;
    static constexpr std::string_view kSettingsWord = "contact_computation";
    static constexpr std::string_view kSettingsDescription = "contact computation settings";
    static constexpr std::string_view kRequiredRecord = "wheel-rail contact record";
    static auto* RecordIn(vehicle_project::ConstOrMutableVehicleProject auto& project) {
        return project.contact_record ? &project.contact_record->definition.computation : nullptr;
    }
};

template <typename Records>
inline constexpr auto kSettingsProperties =
    PropertiesOfSettingsRecord(std::type_identity<typename Records::Record>{});

[[nodiscard]] std::span<const SettingsRecordProperty<configuration::SimulationSettings>>
SimulationSettingsProperties();

template <>
inline const auto kSettingsProperties<SettingsRecords<ProjectSettings::kSimulationSettings>> =
    SimulationSettingsProperties();

template <>
inline constexpr auto kSettingsProperties<SettingsRecords<ProjectSettings::kInitialConditions>> =
    [] {
        using Record = vehicle_project::VehicleProject;
        using State = vehicle_project::ProjectInitialState;
        constexpr auto has_rail_datum = [](const Record& project) {
            return project.contact_record.has_value();
        };
        return std::to_array<SettingsRecordProperty<Record>>({
            {"reference_frame",
             {"Reference frame", "参考系"},
             ReadOnlySettingsMember<Record>(SettingsToken(
                 DerivedSettingsMember<Record, vehicle_project::InitialStateReferenceFrame>{
                     [](const Record& project) { return project.reference_frame(); }},
                 kInitialFrameTokens))},
            {"load_condition_identifier",
             {"Load condition", "载荷工况名"},
             EditableSettingsMember<Record>(SettingsIdentifierMember<Record>{
                 SettingsMember<&Record::initial_state, &State::load_condition_identifier>()})},
            {"rail_profile_identifier",
             {"Rail profile identifier for vertical datum", "竖向基准所属钢轨廓形标识"},
             ReadOnlySettingsMember<Record>(
                 DerivedSettingsMember<Record, std::string>{[](const Record& project) {
                     return project.contact_record->rail_profile_vertical_datum
                         .rail_profile_identifier;
                 }}),
             has_rail_datum},
            {"rail_profile_reference_vertical_offset_meters",
             {"Rail profile vertical datum offset", "钢轨型面竖向基准偏移"},
             EditableSettingsMember<Record>(SettingsRecordMember<Record, double>{
                 [](const Record& project) -> const double& {
                     return project.contact_record->rail_profile_vertical_datum.offset_meters;
                 },
                 [](Record& project, const double& offset) {
                     auto& datum = project.contact_record->rail_profile_vertical_datum;
                     datum.offset_meters = offset;
                     if (project.track)
                         datum.rail_profile_identifier =
                             project.track->cross_section.rail_profile.identifier();
                 }}),
             has_rail_datum},
        });
    }();

// Calls `visitor` with SettingsRecords<settings>{} for the `settings` given at
// run time and returns what it returns, which must be one type for all.
//
// Throws std::invalid_argument when `settings` is none of ProjectSettings'
// enumerators, which only a cast can produce.
template <typename Visitor>
decltype(auto) VisitProjectSettings(ProjectSettings settings, Visitor&& visitor) {
    switch (settings) {
        case ProjectSettings::kSimulationSettings:
            return visitor(SettingsRecords<ProjectSettings::kSimulationSettings>{});
        case ProjectSettings::kGravity:
            return visitor(SettingsRecords<ProjectSettings::kGravity>{});
        case ProjectSettings::kVehicleIdentity:
            return visitor(SettingsRecords<ProjectSettings::kVehicleIdentity>{});
        case ProjectSettings::kInitialConditions:
            return visitor(SettingsRecords<ProjectSettings::kInitialConditions>{});
        case ProjectSettings::kVehicleLayoutZero:
            return visitor(SettingsRecords<ProjectSettings::kVehicleLayoutZero>{});
        case ProjectSettings::kWheel:
            return visitor(SettingsRecords<ProjectSettings::kWheel>{});
        case ProjectSettings::kIrregularity:
            return visitor(SettingsRecords<ProjectSettings::kIrregularity>{});
        case ProjectSettings::kSpectrumParameters:
            return visitor(SettingsRecords<ProjectSettings::kSpectrumParameters>{});
        case ProjectSettings::kAlignment:
            return visitor(SettingsRecords<ProjectSettings::kAlignment>{});
        case ProjectSettings::kLevel:
            return visitor(SettingsRecords<ProjectSettings::kLevel>{});
        case ProjectSettings::kGaugeNarrowing:
            return visitor(SettingsRecords<ProjectSettings::kGaugeNarrowing>{});
        case ProjectSettings::kTrackRoll:
            return visitor(SettingsRecords<ProjectSettings::kTrackRoll>{});
        case ProjectSettings::kTrackCrossSection:
            return visitor(SettingsRecords<ProjectSettings::kTrackCrossSection>{});
        case ProjectSettings::kTrackGeometry:
            return visitor(SettingsRecords<ProjectSettings::kTrackGeometry>{});
        case ProjectSettings::kContactComputation:
            return visitor(SettingsRecords<ProjectSettings::kContactComputation>{});
    }
    throw std::invalid_argument("vehicle project settings " +
                                std::to_string(std::to_underlying(settings)) +
                                " are none of the project's settings");
}

// How a diagnostic names settings: their kSettingsDescription, "wheel
// settings".
inline std::string_view DescribeProjectSettings(ProjectSettings settings) {
    return VisitProjectSettings(
        settings, []<typename Records>(Records) { return Records::kSettingsDescription; });
}

template <typename Records>
std::optional<std::string> MissingSettingsRecord(const typename Records::Record* record) {
    if constexpr (requires { Records::kRequiredRecord; }) {
        if (!record) {
            return std::string(Records::kRequiredRecord) + " required for " +
                   std::string(Records::kSettingsDescription);
        }
    }
    return std::nullopt;
}

}  // namespace orvd::vehicle_project_editing::internal
