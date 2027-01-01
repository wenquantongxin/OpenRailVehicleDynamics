#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>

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
// member states whether it is editable text, a reference or a token.
// These references are the one statement of which element names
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
inline constexpr std::array kReferencedFrame{ElementKind::kRigidBody, ElementKind::kFixedFrame,
                                              ElementKind::kAngleDrivenFrame};
inline constexpr std::array kReferencedContactCarrier{ElementKind::kContactCarrier};
inline constexpr std::array kReferencedRevoluteJoint{ElementKind::kRevoluteJoint};
inline constexpr std::array kSingleCoordinateJoints{ElementKind::kRevoluteJoint,
                                                     ElementKind::kPrismaticJoint};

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

inline constexpr char kFollowStyle[] = "follow_style";
inline constexpr auto kVisualColorChoices = [] {
    constexpr auto& colors = vehicle_project::kVisualColors;
    std::array<TitledChoice, colors.size() + 1> choices{};
    for (std::size_t i = 0; i < colors.size(); ++i)
        choices[i] = {colors[i].rgb, {colors[i].en, colors[i].zh}};
    choices.back() = {kFollowStyle, {"Follow style", "跟随样式"}};
    return TokenChoices(choices);
}();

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

inline constexpr ValueTokens<bool, 2> kNoYesTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"no", {"No", "否"}},
        {"yes", {"Yes", "是"}},
    })),
    .values = {false, true}};

// Every set of axes.
inline constexpr ValueTokens<std::array<bool, 3>, 8> kAxisSetTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"none", {"None", "无"}},
        {"x", {"X axis", "X 轴"}},
        {"y", {"Y axis", "Y 轴"}},
        {"z", {"Z axis", "Z 轴"}},
        {"xy", {"X and Y axes", "X、Y 轴"}},
        {"xz", {"X and Z axes", "X、Z 轴"}},
        {"yz", {"Y and Z axes", "Y、Z 轴"}},
        {"xyz", {"All three axes", "三个轴"}},
    })),
    .values = {{{false, false, false},
                {true, false, false},
                {false, true, false},
                {false, false, true},
                {true, true, false},
                {true, false, true},
                {false, true, true},
                {true, true, true}}}};

// What a constraint holds of the rotation of its second frame against the first.
inline constexpr ValueTokens<multibody_constraints::HeldRotation, 4> kHeldRotationTokens{
    .choices = TokenChoices(std::to_array<TitledChoice>({
        {"nothing", {"Nothing", "不保持"}},
        {"first_x_perpendicular_to_second_y",
         {"First x axis perpendicular to second y axis", "第一 X 轴垂直于第二 Y 轴"}},
        {"z_axes_parallel", {"Z axes parallel", "两 Z 轴平行"}},
        {"everything", {"Everything", "全部保持"}},
    })),
    .values = {multibody_constraints::HeldRotation::kNothing,
               multibody_constraints::HeldRotation::kFirstXPerpendicularToSecondY,
               multibody_constraints::HeldRotation::kZAxesParallel,
               multibody_constraints::HeldRotation::kEverything}};

// The fields of a saturated piecewise-linear damper curve's rows: every member
// of a curve point, in declaration order.
inline constexpr std::array kSaturatedPiecewiseLinearDamperCurveRowFields{
    CurveRowField{
        "relative_velocity_meters_per_second",
        {"Relative velocity", "相对速度"},
        &forces::SaturatedPiecewiseLinearDamperPoint::relative_velocity_meters_per_second},
    CurveRowField{"force_newtons",
                  {"Force", "力"},
                  &forces::SaturatedPiecewiseLinearDamperPoint::force_newtons},
};

// A member naming another element of `referenced_kinds`: required as a
// std::string, or as a std::optional<std::string> a reference that may name
// none. In reference-number rows each row names one required element.
template <typename Record, typename Name>
struct ReferenceMember {
    Name Record::* member;
    std::span<const ElementKind> referenced_kinds;

    std::optional<configuration::FrameUse> frame_use{};
    bool include_subsystems{};

    constexpr bool ReferencesSubsystems() const {
        return frame_use ? configuration::AllowsDescendantFrames(*frame_use) : include_subsystems;
    }
};

template <typename Record>
struct TextMember {
    std::string Record::* member;
};

// A text choice. For an optional member, empty_token selects no stored value.
template <typename Record, typename Text = std::string>
struct TextTokenMember {
    Text Record::* member;
    std::span<const std::string_view> tokens;
    std::span<const PropertyTitle> titles;
    std::string_view empty_token{};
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
                 Eigen::Matrix3d Record::*, Eigen::Quaterniond Record::*, std::string Record::*,
                 TextMember<Record>, ReferenceMember<Record, std::string>,
                 ReferenceMember<Record, std::optional<std::string>>,
                 ReferenceMember<Record, ReferenceNumberRows>, TextTokenMember<Record>,
                 TextTokenMember<Record, std::optional<std::string>>,
                 ValueTokenMember<Record, wheel_rail_contact::WheelSide>,
                 ValueTokenMember<Record, multibody_constraints::HeldRotation>,
                 ValueTokenMember<Record, std::array<bool, 3>>, ValueTokenMember<Record, bool>,
                 SaturatedPiecewiseLinearDamperCurve Record::*, forces::TimeValue Record::*>;

// Section headings for the property panel.
enum class PropertySection {
    kMassAndInertia,
    kAppearance,
    kInitialReferenceFrame,
    kBodyFrame,
};

// One property: a member of the record, that member's own name, and the
// section it is shown in where its kind's properties are shown in sections.
template <typename Record>
struct RecordProperty {
    std::string_view name;
    PropertyTitle title;
    RecordMember<Record> member;
    std::optional<PropertySection> section{};
    std::span<const PropertyTitle> component_titles{};
    bool color_swatches{};
    std::optional<PropertyTitle> derivative_title{};
};

template <typename Record, typename Name, std::size_t count>
constexpr ReferenceMember<Record, Name> Reference(
    Name Record::* member, const std::array<ElementKind, count>& referenced_kinds,
    std::optional<configuration::FrameUse> use = {}) {
    return {member, referenced_kinds, use};
}

template <typename Record, typename Name, std::size_t count>
constexpr ReferenceMember<Record, Name> ReferenceIncludingSubsystems(
    Name Record::* member, const std::array<ElementKind, count>& referenced_kinds) {
    return {member, referenced_kinds, {}, true};
}

template <typename Record, typename Text, std::size_t count>
constexpr TextTokenMember<Record, Text> Token(Text Record::* member,
                                             const TokenChoices<count>& choices,
                                             std::string_view empty_token = {}) {
    return {member, choices.tokens, choices.titles, empty_token};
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

template <typename Record>
constexpr RecordProperty<Record> VisualColorProperty() {
    return {.name = "color",
            .title = {"Color", "颜色"},
            .member = Token(&Record::color, kVisualColorChoices, kFollowStyle),
            .section = PropertySection::kAppearance,
            .color_swatches = true};
}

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
        {"body_name", {"Owner frame", "所属坐标系"},
         Reference(&Record::body_name, kReferencedRigidBody, configuration::FrameUse::kMarkerOwner)},
        {"position_in_body_frame_meters",
         {"Position in owner frame", "在所属坐标系中的位置"},
         &Record::position_in_body_frame_meters},
        {"rotation_in_body_frame",
         {"Orientation in owner frame", "相对所属坐标系的朝向"},
         &Record::rotation_in_body_frame},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::VehicleAngleDrivenFrameDefinition>) {
    using Record = configuration::VehicleAngleDrivenFrameDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedRigidBody, configuration::FrameUse::kMarkerOwner)},
        {"zero_position_in_parent_frame_meters", {"Zero position in parent frame (m)", "父系零位位置 (m)"},
         &Record::zero_position_in_parent_frame_meters},
        {"zero_rotation_in_parent_frame", {"Zero orientation in parent frame", "父系零位朝向"},
         &Record::zero_rotation_in_parent_frame},
        {"axis_in_parent_frame", {"Axis in parent frame", "父系转轴"}, &Record::axis_in_parent_frame},
        {"angle_channel_name", {"Angle channel name", "转角通道名"}, TextMember{&Record::angle_channel_name}},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleRevoluteJointDefinition>) {
    using Record = configuration::VehicleRevoluteJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame, configuration::FrameUse::kJointParent)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame, configuration::FrameUse::kJointChild)},
        {"axis_in_parent_frame",
         {"Axis in parent frame", "转轴在父坐标系中的方向"},
         &Record::axis_in_parent_frame},
        {"damping_newton_metre_seconds_per_radian",
         {"Rotational damping", "转动阻尼"},
         &Record::damping_newton_metre_seconds_per_radian},
    });
}

inline constexpr PropertyTitle kAngleAxes[]{{"Roll", "滚转"}, {"Pitch", "俯仰"}, {"Yaw", "偏航"}};

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleBallRpyJointDefinition>) {
    using Record = configuration::VehicleBallRpyJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame, configuration::FrameUse::kJointParent)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame, configuration::FrameUse::kJointChild)},
        {"default_roll_pitch_yaw_angles_radians",
         {"Default roll, pitch and yaw", "默认滚转、俯仰和偏航角"},
         &Record::default_roll_pitch_yaw_angles_radians,
         {},
         kAngleAxes},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehiclePrismaticJointDefinition>) {
    using Record = configuration::VehiclePrismaticJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame, configuration::FrameUse::kJointParent)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame, configuration::FrameUse::kJointChild)},
        {"axis_in_parent_frame", {"Axis in parent frame", "移动轴在父坐标系中的方向"},
         &Record::axis_in_parent_frame},
        {"damping_newton_seconds_per_meter", {"Linear damping", "平移阻尼"},
         &Record::damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::VehicleWeldJointDefinition>) {
    using Record = configuration::VehicleWeldJointDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"parent_frame_name", kParentFrameTitle,
         Reference(&Record::parent_frame_name, kReferencedFrame, configuration::FrameUse::kJointParent)},
        {"child_frame_name", kChildFrameTitle,
         Reference(&Record::child_frame_name, kReferencedFrame, configuration::FrameUse::kJointChild)},
    });
}

template <class Parameters>
constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::ForceElementDefinition<Parameters>>) {
    using Record = configuration::ForceElementDefinition<Parameters>;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame,
                   configuration::FrameUse::kForceEnd)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame,
                   configuration::FrameUse::kForceEnd)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::ForceElementDefinition<forces::PointPlaneContactParameters>>
        record) {
    auto properties = PropertiesOfRecord<forces::PointPlaneContactParameters>(record);
    properties[1].title = {"Plane frame (+z into the solid)", "平面坐标系（+z 指向实体）"};
    properties[2].title = {"Contact point frame (origin)", "接触点坐标系（取原点）"};
    return properties;
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::ForceElementDefinition<forces::PrescribedForceParameters>>
        record) {
    auto properties = PropertiesOfRecord<forces::PrescribedForceParameters>(record);
    properties[1].title = {"Direction frame", "方向坐标系"};
    properties[2].title = {"Application frame", "作用点坐标系"};
    return properties;
}

template <class Parameters>
constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::SingleAxisForceElementDefinition<Parameters>>) {
    using Record = configuration::SingleAxisForceElementDefinition<Parameters>;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"reference_frame_name", kReferenceFrameTitle,
         Reference(&Record::reference_frame_name, kReferencedFrame,
                   configuration::FrameUse::kForceEnd)},
        {"opposite_frame_name", kOppositeFrameTitle,
         Reference(&Record::opposite_frame_name, kReferencedFrame,
                   configuration::FrameUse::kForceEnd)},
        {"axis", {"Force direction", "作用方向"}, Token(&Record::axis, kForceElementAxisTokens)},
    });
}

template <class Parameters>
constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::RevoluteForceElementDefinition<Parameters>>) {
    using Record = configuration::RevoluteForceElementDefinition<Parameters>;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"joint_name", {"Revolute joint", "转动铰"},
         ReferenceIncludingSubsystems(&Record::joint_name, kReferencedRevoluteJoint)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<forces::TranslationalSpringDamperParameters>) {
    using Record = forces::TranslationalSpringDamperParameters;
    return std::to_array<RecordProperty<Record>>({
        {"stiffness_newtons_per_meter",
         {"Stiffness", "刚度"},
         &Record::stiffness_newtons_per_meter},
        {"damping_newton_seconds_per_meter",
         {"Damping", "阻尼"},
         &Record::damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleCoordinateCouplingDefinition>) {
    using Record = configuration::VehicleCoordinateCouplingDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"terms", {"Terms", "各项"},
         ReferenceIncludingSubsystems(&Record::terms, kSingleCoordinateJoints)},
        {"constant", {"Constant", "常数"}, &Record::constant},
        {"may_be_redundant", {"Allow redundancy", "允许冗余"},
         Token(&Record::may_be_redundant, kNoYesTokens)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleDistanceConstraintDefinition>) {
    using Record = configuration::VehicleDistanceConstraintDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"first_frame_name", {"First frame", "第一坐标系"},
         Reference(&Record::first_frame_name, kReferencedFrame,
                   configuration::FrameUse::kConstraintEnd)},
        {"second_frame_name", {"Second frame", "第二坐标系"},
         Reference(&Record::second_frame_name, kReferencedFrame,
                   configuration::FrameUse::kConstraintEnd)},
        {"distance_meters", {"Distance", "距离"}, &Record::distance_meters},
        {"may_be_redundant", {"Allow redundancy", "允许冗余"},
         Token(&Record::may_be_redundant, kNoYesTokens)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::VehicleFramePairConstraintDefinition>) {
    using Record = configuration::VehicleFramePairConstraintDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"first_frame_name", {"First frame", "第一坐标系"},
         Reference(&Record::first_frame_name, kReferencedFrame,
                   configuration::FrameUse::kConstraintEnd)},
        {"second_frame_name", {"Second frame", "第二坐标系"},
         Reference(&Record::second_frame_name, kReferencedFrame,
                   configuration::FrameUse::kConstraintEnd)},
        {"origins_held_along",
         {"Origins held together along axes of the first frame",
          "沿第一坐标系的轴保持原点重合"},
         Token(&Record::origins_held_along, kAxisSetTokens)},
        {"held_rotation", {"Rotation held", "保持的相对转动"},
         Token(&Record::held_rotation, kHeldRotationTokens)},
        {"may_be_redundant", {"Allow redundancy", "允许冗余"},
         Token(&Record::may_be_redundant, kNoYesTokens)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<forces::RollSpringDamperCoupleParameters>) {
    using Record = forces::RollSpringDamperCoupleParameters;
    return std::to_array<RecordProperty<Record>>({
        {"stiffness_newton_meters_per_radian",
         {"Torsional stiffness", "扭转刚度"},
         &Record::stiffness_newton_meters_per_radian},
        {"damping_newton_meter_seconds_per_radian",
         {"Torsional damping", "扭转阻尼"},
         &Record::damping_newton_meter_seconds_per_radian},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<forces::SeriesSpringViscousDamperParameters>) {
    using Record = forces::SeriesSpringViscousDamperParameters;
    return std::to_array<RecordProperty<Record>>({
        {"series_stiffness_newtons_per_meter",
         {"Spring stiffness", "弹簧刚度"},
         &Record::series_stiffness_newtons_per_meter},
        {"series_damping_newton_seconds_per_meter",
         {"Viscous damping", "黏性阻尼"},
         &Record::series_damping_newton_seconds_per_meter},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<forces::PointToPointSeriesSpringBilinearDamperParameters>) {
    using Record = forces::PointToPointSeriesSpringBilinearDamperParameters;
    return std::to_array<RecordProperty<Record>>({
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
    std::type_identity<forces::SaturatedPiecewiseLinearDamperParameters>) {
    using Record = forces::SaturatedPiecewiseLinearDamperParameters;
    return std::to_array<RecordProperty<Record>>({
        {"curve", {"Force–velocity curve", "力–速度曲线"}, &Record::curve},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<forces::ReferenceFrameLinearBushingParameters>) {
    using Record = forces::ReferenceFrameLinearBushingParameters;
    return std::to_array<RecordProperty<Record>>({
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
    std::type_identity<forces::PointToPointLinearSpringDamperParameters>) {
    using Record = forces::PointToPointLinearSpringDamperParameters;
    return std::to_array<RecordProperty<Record>>({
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
    std::type_identity<forces::PointToPointHystereticSpringParameters>) {
    using Record = forces::PointToPointHystereticSpringParameters;
    return std::to_array<RecordProperty<Record>>({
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

constexpr auto PropertiesOfRecord(std::type_identity<forces::PointPlaneContactParameters>) {
    using Record = forces::PointPlaneContactParameters;
    return std::to_array<RecordProperty<Record>>({
        {"normal_stiffness_newtons_per_meter",
         {"Normal stiffness (N/m)", "法向刚度 (N/m)"},
         &Record::normal_stiffness_newtons_per_meter},
        {"normal_damping_newton_seconds_per_meter",
         {"Normal damping (N·s/m)", "法向阻尼 (N·s/m)"},
         &Record::normal_damping_newton_seconds_per_meter},
        {"damping_transition_depth_meters",
         {"Damping transition depth (m)", "阻尼过渡深度 (m)"},
         &Record::damping_transition_depth_meters},
        {"friction_coefficient",
         {"Friction coefficient", "摩擦系数"},
         &Record::friction_coefficient},
        {"friction_transition_speed_meters_per_second",
         {"Friction transition speed (m/s, no static friction at rest)",
          "摩擦过渡速度（零速时无静摩擦）(m/s)"},
         &Record::friction_transition_speed_meters_per_second},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<forces::RevoluteSpringDamperParameters>) {
    using Record = forces::RevoluteSpringDamperParameters;
    return std::to_array<RecordProperty<Record>>({
        {"stiffness_newton_meters_per_radian",
         {"Stiffness (N·m/rad)", "刚度 (N·m/rad)"},
         &Record::stiffness_newton_meters_per_radian},
        {"damping_newton_meter_seconds_per_radian",
         {"Damping (N·m·s/rad)", "阻尼 (N·m·s/rad)"},
         &Record::damping_newton_meter_seconds_per_radian},
        {.name = "nominal_angle_radians",
         .title = {"Nominal angle (rad)", "名义角度 (rad)"},
         .member = &Record::nominal_angle_radians,
         .derivative_title = PropertyTitle{"Nominal angular velocity (rad/s)", "名义角速度 (rad/s)"}},
        {"additional_torque_newton_meters",
         {"Additional torque (N·m)", "附加力矩 (N·m)"},
         &Record::additional_torque_newton_meters},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<forces::PrescribedForceParameters>) {
    using Record = forces::PrescribedForceParameters;
    return std::to_array<RecordProperty<Record>>({
        {"direction_in_reference_frame",
         {"Vector in direction frame", "方向坐标系中的向量"},
         &Record::direction_in_reference_frame},
        {"force_newtons", {"Force (N)", "力 (N)"}, &Record::force_newtons},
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

constexpr auto PropertiesOfRecord(std::type_identity<forces::ActiveTorqueCoupleDefinition>) {
    using Record = forces::ActiveTorqueCoupleDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"channel_name", kNameTitle, &Record::channel_name},
        {"axis_provider_body_name", {"Axis provider", "定轴体"}, Reference(&Record::axis_provider_body_name, kReferencedRigidBody)},
        {"driven_body_name", {"Driven body", "受驱体"}, Reference(&Record::driven_body_name, kReferencedRigidBody)},
        {"reaction_body_name", {"Reaction body", "反作用体"}, Reference(&Record::reaction_body_name, kReferencedRigidBody)},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<forces::TyreRoadContactDefinition>) {
    using Record = forces::TyreRoadContactDefinition;
    return std::to_array<RecordProperty<Record>>({
        {"name", kNameTitle, &Record::name},
        {"wheel_body_name", {"Wheel body", "车轮刚体"},
         Reference(&Record::wheel_body_name, kReferencedRigidBody, configuration::FrameUse::kBodyOrigin)},
        {"longitudinal_friction", {"Longitudinal road friction", "路面纵向摩擦系数"}, &Record::longitudinal_friction},
        {"lateral_friction", {"Lateral road friction", "路面横向摩擦系数"}, &Record::lateral_friction},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<tyre_road_contact::Fe253Parameters>) {
    using Record = tyre_road_contact::Fe253Parameters;
    return std::to_array<RecordProperty<Record>>({
        {"parameters.free_radius_meters", {"Free radius (m)", "自由半径 (m)"},
         &Record::free_radius_meters},
        {"parameters.vertical_stiffness_newtons_per_meter", {"Vertical stiffness (N/m)", "垂向刚度 (N/m)"},
         &Record::vertical_stiffness_newtons_per_meter},
        {"parameters.vertical_damping_newton_seconds_per_meter", {"Vertical damping (N·s/m)", "垂向阻尼 (N·s/m)"},
         &Record::vertical_damping_newton_seconds_per_meter},
        {"parameters.nominal_load_newtons", {"Nominal load (N)", "名义载荷 (N)"},
         &Record::nominal_load_newtons},
        {"parameters.nominal_friction", {"Nominal friction", "名义摩擦系数"},
         &Record::nominal_friction},
        {"parameters.longitudinal_slip_stiffness_newtons", {"Longitudinal slip stiffness (N)", "纵向滑移刚度 (N)"},
         &Record::longitudinal_slip_stiffness_newtons},
        {"parameters.lateral_slip_stiffness_newtons", {"Lateral slip stiffness (N)", "横向滑移刚度 (N)"},
         &Record::lateral_slip_stiffness_newtons},
        {"parameters.lateral_stiffness_load_slope", {"Lateral stiffness load slope (N/N)", "横向滑移刚度载荷斜率 (N/N)"},
         &Record::lateral_stiffness_load_slope},
        {"parameters.sliding_slip", {"Sliding slip", "滑动滑移量"},
         &Record::sliding_slip},
        {"parameters.sliding_force_newtons", {"Sliding force (N)", "滑动力 (N)"},
         &Record::sliding_force_newtons},
        {"parameters.asymptotic_force_newtons", {"Asymptotic force (N)", "渐近力 (N)"},
         &Record::asymptotic_force_newtons},
        {"parameters.inflation_pressure_kilopascals", {"Inflation pressure (kPa)", "胎压 (kPa)"},
         &Record::inflation_pressure_kilopascals},
        {"parameters.nominal_width_meters", {"Nominal width (m)", "名义宽度 (m)"},
         &Record::nominal_width_meters},
        {"parameters.relaxation_length_meters", {"Relaxation length (m)", "松弛长度 (m)"},
         &Record::relaxation_length_meters},
        {"parameters.rolling_resistance_coefficient", {"Rolling resistance coefficient", "滚阻系数"},
         &Record::rolling_resistance_coefficient},
        {"parameters.effective_radius_coefficient", {"Effective rolling radius coefficient", "有效滚动半径系数"},
         &Record::effective_radius_coefficient},
        {"parameters.lateral_stiffness_newtons_per_meter", {"Lateral stiffness (N/m)", "横向刚度 (N/m)"},
         &Record::lateral_stiffness_newtons_per_meter},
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
        VisualColorProperty<Record>(),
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
        VisualColorProperty<Record>(),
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
        VisualColorProperty<Record>(),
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

inline constexpr PropertyTitle kCartesianAxes[]{
    {"X axis", "X 轴"}, {"Y axis", "Y 轴"}, {"Z axis", "Z 轴"}};
inline constexpr PropertyTitle kLateral{"Lateral", "横向"};
inline constexpr PropertyTitle kVertical{"Vertical", "竖向"};
inline constexpr PropertyTitle kTrackPositionAxes[]{{"Station", "里程"}, kLateral, kVertical};
inline constexpr PropertyTitle kTrackVelocityAxes[]{{"Longitudinal", "纵向"}, kLateral, kVertical};

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::FreeBodyInitialState>) {
    using Record = vehicle_project::FreeBodyInitialState;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.position_meters",
         {"Position", "位置"},
         &Record::position_meters,
         PropertySection::kInitialReferenceFrame,
         kTrackPositionAxes},
        {"initial_state.rotation_reference_from_body",
         {"Orientation", "朝向"},
         &Record::rotation_reference_from_body,
         PropertySection::kInitialReferenceFrame},
        {"initial_state.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_"
         "second",
         {"Initial velocity", "初始速度"},
         &Record::body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second,
         PropertySection::kInitialReferenceFrame,
         kTrackVelocityAxes},
        {"initial_state.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_"
         "second",
         {"Initial angular velocity", "初始角速度"},
         &Record::body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second,
         PropertySection::kBodyFrame,
         kCartesianAxes},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::RevoluteJointStartupState>) {
    using Record = configuration::RevoluteJointStartupState;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.position_radians",
         {"Initial angle", "初始角度"},
         &Record::position_radians},
        {"initial_state.angular_rate_radians_per_second",
         {"Initial relative angular rate", "初始相对角速率"},
         &Record::angular_rate_radians_per_second},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::BallRpyJointStartupState>) {
    using Record = configuration::BallRpyJointStartupState;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.roll_pitch_yaw_angles_radians",
         {"Initial angles", "初始角度"},
         &Record::roll_pitch_yaw_angles_radians,
         {},
         kAngleAxes},
        {"initial_state.angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_"
         "second",
         {"Initial angular velocity in parent frame", "父坐标系中的初始角速度"},
         &Record::angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second,
         {},
         kCartesianAxes},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::PrismaticJointInitialState>) {
    using Record = configuration::PrismaticJointInitialState;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.displacement_meters", {"Initial displacement", "初始位移"},
         &Record::displacement_meters},
        {"initial_state.linear_rate_meters_per_second", {"Initial linear rate", "初始线速度"},
         &Record::linear_rate_meters_per_second},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<configuration::TyreLateralForceInitialState>) {
    using Record = configuration::TyreLateralForceInitialState;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.lateral_force_newtons", {"Initial lateral force", "初始横向力"},
         &Record::lateral_force_newtons},
    });
}

template <typename Record>
    requires requires { &Record::reference_end_axial_force_newtons; }
constexpr auto PropertiesOfRecord(std::type_identity<Record>) {
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.reference_end_axial_force_newtons",
         {"Initial internal force", "初始内力"},
         &Record::reference_end_axial_force_newtons},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::TranslationalSpringDamperNominalForce>) {
    using Record = configuration::TranslationalSpringDamperNominalForce;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.force_on_reference_end_in_reference_frame_newtons",
         {"Preload in reference-end frame", "参考端坐标系中的预载"},
         &Record::force_on_reference_end_in_reference_frame_newtons,
         {},
         kCartesianAxes},
        {"initial_state.components_kept_by_preload",
         {"Kept when preloads are calculated", "计算预载荷时保持的分量"},
         Token(&Record::components_kept_by_preload, kAxisSetTokens)},
    });
}

constexpr auto PropertiesOfRecord(
    std::type_identity<configuration::PointToPointHystereticSpringNominalForce>) {
    using Record = configuration::PointToPointHystereticSpringNominalForce;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.axial_force_newtons",
         {"Preload (spring force at the nominal length, tension positive)",
          "预载荷（名义长度下的弹性力，拉为正）"},
         &Record::axial_force_newtons},
        {"initial_state.kept_by_preload",
         {"Kept when preloads are calculated", "计算预载荷时保持"},
         Token(&Record::kept_by_preload, kNoYesTokens)},
    });
}

constexpr auto PropertiesOfRecord(std::type_identity<vehicle_project::CarrierTargetSupportForces>) {
    using Record = vehicle_project::CarrierTargetSupportForces;
    return std::to_array<RecordProperty<Record>>({
        {"initial_state.left_support_force_newtons",
         {"Left target wheel load", "左轮目标轮载"},
         &Record::left_support_force_newtons},
        {"initial_state.right_support_force_newtons",
         {"Right target wheel load", "右轮目标轮载"},
         &Record::right_support_force_newtons},
    });
}

template <typename Record>
inline constexpr auto kRecordProperties = PropertiesOfRecord(std::type_identity<Record>{});

// Visits the mechanical record and the initial record it owns, if present.
template <typename Kind, typename State, typename Record, typename Visit>
void VisitPropertyRecords(State* state, const std::string& initial_name, Record& record, Visit visit) {
    visit(record);
    if constexpr (requires { record.parameters; })
        visit(record.parameters);
    if constexpr (vehicle_project::KindWithInitialRecord<Kind>) {
        if (state && Kind::HasInitialRecord(record)) {
            auto& initial = state->*Kind::kInitialRecords;
            const auto found = std::ranges::find(initial, initial_name, Kind::kInitialName);
            if (found != initial.end())
                visit(*found);
        }
    }
}

template <typename Kind, typename Project, typename Record, typename Visit>
void VisitPropertyRecords(Project& project, Record& record, Visit visit) {
    VisitPropertyRecords<Kind>(&project.initial_state, record.*Kind::kElementName, record, visit);
}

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

}  // namespace orvd::vehicle_project_editing::internal
