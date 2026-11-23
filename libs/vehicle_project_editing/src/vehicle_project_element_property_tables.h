#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

#include "orvd/configuration/point_to_point_spring_definitions.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"
#include "orvd/wheel_rail_contact/profile_points.h"

// What every member of every element record is: the one place that knows.
//
// Each record type has a table listing its members in declaration order, each
// under its own name, with what it holds. A number, a 3-vector, a rotation and
// a curve say so by their types. A text member is the element's own name when
// it is the member ElementKindRecords states as kElementName; every other text
// member is a reference, stating the kinds it may name, or a token, stating
// its choices. These references are the one statement of which element names
// which: checking a reference that is set, finding what a removal takes with
// it, following a rename and describing a reference to an interface all read
// them here.
//
// DescribeElementProperties lists a kind's properties in its table's order and
// a rigid body's body-keyed properties after them; reading and assigning walk
// the same order. A rigid body's properties also state the section they are
// shown in. Whether a rigid body moves freely in the world is no property: its
// attachment states it (vehicle_project_rigid_body_attachments.h).

namespace orvd::vehicle_project_editing::internal {

using vehicle_project::ElementKind;

// The kinds a reference may name. Each set lies within one name space
// (vehicle_project_element_name_spaces.h), so that a name identifies the element named. A
// frame reference names a fixed frame or a rigid body, which stands for the
// body's own frame.
inline constexpr std::array kReferencedRigidBody{ElementKind::kRigidBody};
inline constexpr std::array kReferencedFrame{ElementKind::kRigidBody, ElementKind::kFixedFrame};
inline constexpr std::array kReferencedContactCarrier{ElementKind::kContactCarrier};
inline constexpr std::array kReferencedRevoluteJoint{ElementKind::kRevoluteJoint};

struct TitledChoice {
    std::string_view token;
    PropertyTitle title;
};

template <std::size_t count>
struct TokenChoices {
    std::array<std::string_view, count> tokens;
    std::array<PropertyTitle, count> titles;

    constexpr explicit TokenChoices(const std::array<TitledChoice, count>& choices) {
        for (std::size_t i = 0; i < count; ++i) {
            tokens[i] = choices[i].token;
            titles[i] = choices[i].title;
        }
    }
};

inline constexpr TokenChoices kForceElementAxisTokens(std::to_array<TitledChoice>({
    {"longitudinal", {"Longitudinal", "纵向"}},
    {"lateral", {"Lateral", "横向"}},
    {"vertical", {"Vertical", "垂向"}},
}));

inline constexpr TokenChoices kVisualStyleChoices(std::to_array<TitledChoice>({
    {"shell", {"Shell", "外壳"}},
    {"glass", {"Glass", "玻璃"}},
    {"floor", {"Floor", "地板"}},
    {"structure", {"Structure", "结构件"}},
    {"accent", {"Accent", "强调色"}},
    {"dark", {"Dark", "深色"}},
}));
static_assert(kVisualStyleChoices.tokens == vehicle_project::kVisualAppearances);

template <typename Value, std::size_t count>
struct ValueTokens {
    TokenChoices<count> choices;
    std::array<Value, count> values;
};

inline constexpr ValueTokens<wheel_rail_contact::WheelSide, 2> kWheelSideTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"left", {"Left", "左侧"}},
        {"right", {"Right", "右侧"}},
    })),
    .values = {wheel_rail_contact::WheelSide::kLeft, wheel_rail_contact::WheelSide::kRight}};

// The fields of a saturated piecewise-linear damper curve's rows: every member
// of a curve point, in declaration order.
inline constexpr std::array kSaturatedPiecewiseLinearDamperCurveRowFields{
    CurveRowField{"relative_velocity_meters_per_second",
                  {"Relative velocity", "相对速度"},
                  &configuration::VehicleSaturatedPiecewiseLinearDamperPointDefinition::
                      relative_velocity_meters_per_second},
    CurveRowField{
        "force_newtons",
        {"Force", "力"},
        &configuration::VehicleSaturatedPiecewiseLinearDamperPointDefinition::force_newtons},
};

// A member naming another element of `referenced_kinds`: required as a
// std::string, or as a std::optional<std::string> a reference that may name
// none.
template <typename Record, typename Name>
struct ReferenceMember {
    Name Record::* member;
    std::span<const ElementKind> referenced_kinds;
};

// A member holding one of `tokens` as its text.
template <typename Record>
struct TextTokenMember {
    std::string Record::* member;
    std::span<const std::string_view> tokens;
    std::span<const PropertyTitle> titles;
};

// A member holding the value one of `tokens` stands for.
template <typename Record, typename Value>
struct ValueTokenMember {
    Value Record::* member;
    std::span<const std::string_view> tokens;
    std::span<const PropertyTitle> titles;
    std::span<const Value> values;
};

// A pointer to one member of `Record`, with what the member holds.
template <typename Record>
using RecordMember =
    std::variant<double Record::*, std::optional<double> Record::*, Eigen::Vector3d Record::*,
                 Eigen::Matrix3d Record::*, std::string Record::*,
                 ReferenceMember<Record, std::string>,
                 ReferenceMember<Record, std::optional<std::string>>, TextTokenMember<Record>,
                 ValueTokenMember<Record, wheel_rail_contact::WheelSide>,
                 SaturatedPiecewiseLinearDamperCurve Record::*>;

// Section headings for the property panel.
enum class PropertySection {
    kMassAndInertia,
    kAppearance,
    // Its station offset along the track from the vehicle layout zero, which
    // the dynamics use.
    kStationAlongTheTrack,
    // Its placement offsets and rotation, which only place it in the drawing.
    kPreviewPlacement,
};

inline Title DescribePropertySection(PropertySection section) {
    switch (section) {
        case PropertySection::kAppearance:
            return {.en = "Appearance", .zh = "外观"};
        case PropertySection::kMassAndInertia:
            return {.en = "Mass and inertia", .zh = "质量与惯量"};
        case PropertySection::kStationAlongTheTrack:
            return {.en = "Station along the track, from the vehicle layout zero",
                    .zh = "沿线路的站位（相对车辆布局零点）"};
        case PropertySection::kPreviewPlacement:
            return {.en = "Preview placement", .zh = "预览摆放"};
    }
    throw std::logic_error("a property section no enumerator of PropertySection names");
}

// One property: a member of the record, that member's own name, and the
// section it is shown in where its kind's properties are shown in sections.
template <typename Record>
struct RecordProperty {
    std::string_view name;
    PropertyTitle title;
    RecordMember<Record> member;
    std::optional<PropertySection> section{};
};

template <typename Record, typename Name, std::size_t count>
constexpr ReferenceMember<Record, Name> Reference(
    Name Record::* member, const std::array<ElementKind, count>& referenced_kinds) {
    return {member, referenced_kinds};
}

template <typename Record, std::size_t count>
constexpr TextTokenMember<Record> Token(std::string Record::* member,
                                        const TokenChoices<count>& choices) {
    return {member, choices.tokens, choices.titles};
}

template <typename Record, typename Value, std::size_t count>
constexpr ValueTokenMember<Record, Value> Token(Value Record::* member,
                                                const ValueTokens<Value, count>& tokens) {
    return {member, tokens.choices.tokens, tokens.choices.titles, tokens.values};
}

inline constexpr PropertyTitle kNameTitle{"Name", "名称"};
inline constexpr PropertyTitle kBodyTitle{"Body", "所属刚体"};
inline constexpr PropertyTitle kReferenceFrameTitle{"Reference frame", "参考端坐标系"};
inline constexpr PropertyTitle kOppositeFrameTitle{"Opposite frame", "对端坐标系"};
inline constexpr PropertyTitle kParentFrameTitle{"Parent frame", "父坐标系"};
inline constexpr PropertyTitle kChildFrameTitle{"Child frame", "子坐标系"};
inline constexpr PropertyTitle kStyleTitle{"Style", "样式"};

// A rigid body's moves_freely_in_world is left out: the body's attachment
// states it.
constexpr auto PropertiesOfRecord(std::type_identity<configuration::VehicleRigidBodyDefinition>) {
    using Record = configuration::VehicleRigidBodyDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"mass_kilograms",
         {"Mass", "质量"},
         &Record::mass_kilograms,
         PropertySection::kMassAndInertia},
        {"center_of_mass_in_body_frame_meters",
         {"Center of mass", "质心位置"},
         &Record::center_of_mass_in_body_frame_meters,
         PropertySection::kMassAndInertia},
        {"inertia_moments_about_center_of_mass_kilogram_square_meters",
         {"Moments of inertia about the center of mass", "绕质心的转动惯量"},
         &Record::inertia_moments_about_center_of_mass_kilogram_square_meters,
         PropertySection::kMassAndInertia},
        {"inertia_products_about_center_of_mass_kilogram_square_meters",
         {"Products of inertia about the center of mass", "质心惯量积"},
         &Record::inertia_products_about_center_of_mass_kilogram_square_meters,
         PropertySection::kMassAndInertia},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::VehicleFixedFrameDefinition>) {
    using Record = configuration::VehicleFixedFrameDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"position_in_body_frame_meters",
         {"Position in body frame", "在刚体中的位置"},
         &Record::position_in_body_frame_meters},
        {"rotation_in_body_frame",
         {"Orientation in body frame", "相对刚体的朝向"},
         &Record::rotation_in_body_frame},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleRevoluteJointDefinition>) {
    using Record = configuration::VehicleRevoluteJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame)},
        {"axis_in_parent_frame",
         {"Axis in parent frame", "转轴在父坐标系中的方向"},
         &Record::axis_in_parent_frame},
        {"damping_newton_metre_seconds_per_radian",
         {"Rotational damping", "转动阻尼"},
         &Record::damping_newton_metre_seconds_per_radian},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleBallRpyJointDefinition>) {
    using Record = configuration::VehicleBallRpyJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame)},
        {"default_roll_pitch_yaw_angles_radians",
         {"Default roll, pitch and yaw", "默认滚转、俯仰和偏航角"},
         &Record::default_roll_pitch_yaw_angles_radians},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::VehicleWeldJointDefinition>) {
    using Record = configuration::VehicleWeldJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleTranslationalSpringDamperDefinition>) {
    using Record = configuration::VehicleTranslationalSpringDamperDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"stiffness_newtons_per_meter",
         {"Stiffness", "刚度"},
         &Record::stiffness_newtons_per_meter},
        {"damping_newton_seconds_per_meter",
         {"Damping", "阻尼"},
         &Record::damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleRollSpringDamperCoupleDefinition>) {
    using Record = configuration::VehicleRollSpringDamperCoupleDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"stiffness_newton_meters_per_radian",
         {"Torsional stiffness", "扭转刚度"},
         &Record::stiffness_newton_meters_per_radian},
        {"damping_newton_meter_seconds_per_radian",
         {"Torsional damping", "扭转阻尼"},
         &Record::damping_newton_meter_seconds_per_radian},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleSeriesSpringViscousDamperDefinition>) {
    using Record = configuration::VehicleSeriesSpringViscousDamperDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"axis", {"Force direction", "作用方向"}, Token(&Record::axis, kForceElementAxisTokens)},
        {"series_stiffness_newtons_per_meter",
         {"Spring stiffness", "弹簧刚度"},
         &Record::series_stiffness_newtons_per_meter},
        {"series_damping_newton_seconds_per_meter",
         {"Viscous damping", "黏性阻尼"},
         &Record::series_damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehiclePointToPointSeriesSpringBilinearDamperDefinition>) {
    using Record = configuration::VehiclePointToPointSeriesSpringBilinearDamperDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"series_stiffness_newtons_per_meter",
         {"Spring stiffness", "弹簧刚度"},
         &Record::series_stiffness_newtons_per_meter},
        {"damping_below_knee_newton_seconds_per_meter",
         {"Damping below the knee", "拐点以内阻尼"},
         &Record::damping_below_knee_newton_seconds_per_meter},
        {"knee_force_newtons", {"Knee force", "拐点力"}, &Record::knee_force_newtons},
        {"damping_above_knee_newton_seconds_per_meter",
         {"Damping above the knee", "拐点以外阻尼"},
         &Record::damping_above_knee_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleSaturatedPiecewiseLinearDamperDefinition>) {
    using Record = configuration::VehicleSaturatedPiecewiseLinearDamperDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"axis", {"Force direction", "作用方向"}, Token(&Record::axis, kForceElementAxisTokens)},
        {"curve", {"Force–velocity curve", "力–速度曲线"}, &Record::curve},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleReferenceFrameLinearBushingDefinition>) {
    using Record = configuration::VehicleReferenceFrameLinearBushingDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"translational_stiffness_newtons_per_meter",
         {"Translational stiffness", "平动刚度"},
         &Record::translational_stiffness_newtons_per_meter},
        {"translational_damping_newton_seconds_per_meter",
         {"Translational damping", "平动阻尼"},
         &Record::translational_damping_newton_seconds_per_meter},
        {"rotational_damping_newton_meter_seconds_per_radian",
         {"Rotational damping", "转动阻尼"},
         &Record::rotational_damping_newton_meter_seconds_per_radian},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::PointToPointLinearSpringDamperDefinition>) {
    using Record = configuration::PointToPointLinearSpringDamperDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"nominal_length_meters", {"Nominal length", "名义长度"}, &Record::nominal_length_meters},
        {"stiffness_newtons_per_meter",
         {"Stiffness", "刚度"},
         &Record::stiffness_newtons_per_meter},
        {"damping_newton_seconds_per_meter",
         {"Damping", "阻尼"},
         &Record::damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::PointToPointHystereticSpringDefinition>) {
    using Record = configuration::PointToPointHystereticSpringDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame)},
        {"nominal_length_meters", {"Nominal length", "名义长度"}, &Record::nominal_length_meters},
        {"stiffness_newtons_per_meter",
         {"Stiffness", "刚度"},
         &Record::stiffness_newtons_per_meter},
        {"hysteresis_ratio", {"Hysteresis ratio", "迟滞比"}, &Record::hysteresis_ratio},
        {"hysteresis_transition_speed_meters_per_second",
         {"Transition speed", "过渡速度"},
         &Record::hysteresis_transition_speed_meters_per_second},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleContactCarrierDeclaration>) {
    using Record = configuration::VehicleContactCarrierDeclaration;
    return std::to_array<RecordProperty<Record>>({
        {"carrier_name", kNameTitle, &Record::carrier_name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"rotation_body_from_nonspinning_wheel_profile",
         {"Wheel profile orientation in body frame", "车轮廓形相对刚体的朝向"},
         &Record::rotation_body_from_nonspinning_wheel_profile},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleContactInterfaceDeclaration>) {
    using Record = configuration::VehicleContactInterfaceDeclaration;
    return std::to_array<RecordProperty<Record>>({
        {"interface_name", kNameTitle, &Record::interface_name},
        {"carrier_name",
         {"Contact carrier", "接触承载体"},
         Reference(&Record::carrier_name, kReferencedContactCarrier)},
        {"wheel_body_name",
         {"Wheel body", "车轮刚体"},
         Reference(&Record::wheel_body_name, kReferencedRigidBody)},
        {"side", {"Wheel side", "轮侧"}, Token(&Record::side, kWheelSideTokens)},
        {"independent_wheel_revolute_joint_name",
         {"Wheel revolute joint", "独立车轮转动铰"},
         Reference(&Record::independent_wheel_revolute_joint_name, kReferencedRevoluteJoint)},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::VisualBox>) {
    using Record = vehicle_project::VisualBox;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"center_in_body_frame_meters",
         {"Center in body frame", "外形中心位置"},
         &Record::center_in_body_frame_meters},
        {"size_meters", {"Size", "尺寸"}, &Record::size_meters},
        {"appearance", kStyleTitle, Token(&Record::appearance, kVisualStyleChoices),
         PropertySection::kAppearance},
        {"corner_radius_meters",
         {"Corner radius", "圆角半径"},
         &Record::corner_radius_meters,
         PropertySection::kAppearance},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::VisualCylinder>) {
    using Record = vehicle_project::VisualCylinder;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"start_in_body_frame_meters",
         {"Start point in body frame", "刚体坐标系中的起点"},
         &Record::start_in_body_frame_meters},
        {"end_in_body_frame_meters",
         {"End point in body frame", "刚体坐标系中的终点"},
         &Record::end_in_body_frame_meters},
        {"radius_meters", {"Radius", "半径"}, &Record::radius_meters},
        {"appearance", kStyleTitle, Token(&Record::appearance, kVisualStyleChoices),
         PropertySection::kAppearance},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::VisualSphere>) {
    using Record = vehicle_project::VisualSphere;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"center_in_body_frame_meters",
         {"Center in body frame", "外形中心位置"},
         &Record::center_in_body_frame_meters},
        {"radius_meters", {"Radius", "半径"}, &Record::radius_meters},
        {"appearance", kStyleTitle, Token(&Record::appearance, kVisualStyleChoices),
         PropertySection::kAppearance},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::VisualAxes>) {
    using Record = vehicle_project::VisualAxes;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"body_name", kBodyTitle, Reference(&Record::body_name, kReferencedRigidBody)},
        {"origin_in_body_frame_meters",
         {"Origin in body frame", "在刚体中的原点位置"},
         &Record::origin_in_body_frame_meters},
        {"length_meters", {"Axis length", "坐标轴长度"}, &Record::length_meters},
    });
}

template <typename Record>
inline constexpr auto kRecordProperties = PropertiesOfRecord(std::type_identity<Record>{});

// Whether the one plain text member KindRecords' table lists is the member
// ElementKindRecords states as the element's own name.
template <typename KindRecords>
consteval bool ListsOwnNameAsTheOnlyPlainText() {
    using Record = typename KindRecords::Record;
    std::size_t plain_text_members = 0;
    for (const RecordProperty<Record>& property : kRecordProperties<Record>) {
        if (const auto* const member = std::get_if<std::string Record::*>(&property.member)) {
            if (*member != KindRecords::kElementName) {
                return false;
            }
            ++plain_text_members;
        }
    }
    return plain_text_members == 1;
}

// The rigid-body properties held outside the body's own record, each in a
// record keyed by the body's name (vehicle_project_records_following_elements.h): its station
// offset in the vehicle definition's mechanical track station layout, and the
// lateral and vertical offsets and the rotation of its drawing placement, so
// that they state where along, across and above the track the body is and
// how it is turned in the drawing. Each is named after its record's member,
// prefixed with where that record lives.
using BodyKeyedMember =
    std::variant<double configuration::VehicleFreeBodyStationOffsetDefinition::*,
                 double vehicle_project::FreeBodyPlacement::*,
                 Eigen::Quaterniond vehicle_project::FreeBodyPlacement::*>;

struct BodyKeyedProperty {
    std::string_view name;
    PropertyTitle title;
    BodyKeyedMember member;
    PropertySection section;
};

inline constexpr std::array kBodyKeyedProperties{
    BodyKeyedProperty{"mechanical_track_station_layout.station_offset_meters",
                      {"Distance along track", "沿线距离"},
                      &configuration::VehicleFreeBodyStationOffsetDefinition::station_offset_meters,
                      PropertySection::kStationAlongTheTrack},
    BodyKeyedProperty{
        "placement.lateral_offset_in_local_track_frame_meters",
        {"Lateral displacement", "横向位移"},
        &vehicle_project::FreeBodyPlacement::lateral_offset_in_local_track_frame_meters,
        PropertySection::kPreviewPlacement},
    BodyKeyedProperty{
        "placement.vertical_offset_in_local_track_frame_meters",
        {"Vertical displacement", "垂向位移"},
        &vehicle_project::FreeBodyPlacement::vertical_offset_in_local_track_frame_meters,
        PropertySection::kPreviewPlacement},
    BodyKeyedProperty{"placement.rotation_local_track_from_body",
                      {"Orientation", "朝向"},
                      &vehicle_project::FreeBodyPlacement::rotation_local_track_from_body,
                      PropertySection::kPreviewPlacement},
};

}  // namespace orvd::vehicle_project_editing::internal
