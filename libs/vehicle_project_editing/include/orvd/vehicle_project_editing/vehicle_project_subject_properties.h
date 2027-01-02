#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <expected>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "orvd/configuration/vehicle_definition.h"
#include "orvd/forces/time_function.h"
#include "orvd/forces/vehicle_force_elements.h"
#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"
#include "orvd/vehicle_project_editing/vehicle_project_titles_in_english_and_chinese.h"

// The properties of a project's elements, settings and indexed rows
// (vehicle_project_property_subjects.h), for an interface that shows, creates
// and edits them without knowing any record's fields.
//
// Each element kind has one fixed list of properties: every member of the
// kind's record, in declaration order, named by the member's own name, which
// already states its meaning and unit (`stiffness_newtons_per_meter`). The
// contact carriers and interfaces list the members of their declarations. A
// rigid body's list leaves out whether it moves freely in the world, which its
// attachment states. Each element also exposes the values of its initial record.
// A free body's pose and linear velocity share a reference frame; its angular
// velocity is expressed in the body frame.
//
// Settings expose project values such as gravity and load condition, or the
// members of a configuration record, including nested members
// (`friction.static_coefficient`).
//
// A description says what a property holds. The element's own name is a
// property like any other: setting it renames the element. A reference names
// another element; its description lists the kinds it may name, all of one
// name space, so that the name identifies the element, and says whether it may
// name none. A token takes one of the listed choices. Visual colours also
// accept any #RRGGBB value. A curve lists the fields of its rows. A text is
// shown as it is: never an element's own name and never a reference. A count
// held as an integer is a number, and an enumeration a token. A rotation, a
// marker's or a carrier's matrix or a free body's initial quaternion, is read and
// edited as an orientation stated by three angles
// (vehicle_project_rotation_from_and_to_roll_pitch_yaw_radians.h).
//
// Of the settings, the gravity, the load condition, the
// wheel's nominal rolling radius and lateral datum, and the rail's gauge,
// gauge measuring depth, two cants and profile origin mode can be edited;
// numeric edits must be finite. A description states
// whether its property can be edited at all; a reading states whether one
// subject's property can be edited now. The gravity can be edited while the
// project states none. Edits go through
// VehicleProjectEditingSession, which validates them and keeps their history.

namespace orvd::vehicle_project_editing {

// What kind of value a property holds, and the C++ type that holds it.
enum class PropertyValueKind {
    // double
    kNumber,
    // Eigen::Vector3d
    kVector3,
    // PropertyOrientation
    kRotation,
    // PropertyText
    kText,
    // ElementOwnName
    kElementName,
    // ReferencedElementName
    kElementReference,
    // PropertyToken
    kToken,
    // SaturatedPiecewiseLinearDamperCurve
    kSaturatedPiecewiseLinearDamperCurve,
    // ReferenceNumberRows
    kReferenceNumberRows,
    // forces::TimeValue (a number or a time table)
    kTimeValue,
};

// The value of a text property, shown as it is.
struct PropertyText {
    std::string text;

    friend bool operator==(const PropertyText&, const PropertyText&) = default;
};

// The value of the property holding an element's own name.
struct ElementOwnName {
    std::string name;

    friend bool operator==(const ElementOwnName&, const ElementOwnName&) = default;
};

// The value of a reference: the name of the element it names, or none, which
// only a reference that may name none can hold.
struct ReferencedElementName {
    std::optional<std::string> name;

    friend bool operator==(const ReferencedElementName&, const ReferencedElementName&) = default;
};

// A listed choice or a custom RGB colour.
struct PropertyToken {
    std::string token;

    friend bool operator==(const PropertyToken&, const PropertyToken&) = default;
};

// The value of a rotation property: an orientation stated by roll, pitch and
// yaw in radians (vehicle_project_rotation_from_and_to_roll_pitch_yaw_radians.h).
//
// A reading gives the matrix the record holds, or the matrix of the
// quaternion it holds, and three angles that give it. A record holding what
// is no rotation, by the rule the check applies to it, is read as it is and
// never repaired: a matrix that is not orthonormal and right-handed has no
// angles, and a quaternion that is not of unit length has neither matrix nor
// angles. An edit gives the three angles alone, and the record then holds the
// rotation they give.
struct PropertyOrientation {
    // The angles come first. Given a vector, std::variant tries each alternative
    // as `T x[] = {vector}`, which for this aggregate initializes the first
    // member. A matrix there makes Clang 20 instantiate Eigen's conversion of
    // three numbers to a 3x3 matrix, where a static assertion fails; GCC 13 does
    // not instantiate it.
    std::optional<Eigen::Vector3d> roll_pitch_yaw_radians{};
    std::optional<Eigen::Matrix3d> matrix{};

    friend bool operator==(const PropertyOrientation&, const PropertyOrientation&) = default;
};

// The non-negative half of a saturated piecewise-linear damper's odd curve.
using SaturatedPiecewiseLinearDamperCurve =
    std::vector<forces::SaturatedPiecewiseLinearDamperPoint>;

// Ordered pairs of a joint reference and a coefficient.
using ReferenceNumberRows =
    std::vector<configuration::VehicleCoordinateCouplingTermDefinition>;

// One property's value, held as the type its value kind names.
using PropertyValue =
    std::variant<double, Eigen::Vector3d, PropertyOrientation, PropertyText, ElementOwnName,
                 ReferencedElementName, PropertyToken, SaturatedPiecewiseLinearDamperCurve,
                 ReferenceNumberRows, forces::TimeValue>;

// Property values by property name, as a new element is given them.
using PropertyValuesByName = std::map<std::string, PropertyValue, std::less<>>;

// Display text backed by the editing layer's static property tables.
struct PropertyTitle {
    std::string_view en;
    std::string_view zh;
};

// One field of a curve's rows: the name a row states it under, and the member
// of a curve point that holds it.
struct CurveRowField {
    std::string_view name;
    PropertyTitle title;
    double forces::SaturatedPiecewiseLinearDamperPoint::* member;
};

struct PropertyDescription {
    std::string_view name;
    PropertyTitle title{};
    PropertyValueKind value_kind{PropertyValueKind::kNumber};
    // Whether the property can be set: in a description of an element kind's
    // or a settings' properties, whether it can be edited at all, a property
    // that cannot being read-only; in a reading, whether that subject's
    // property can be edited now.
    bool editable{false};
    // Kinds a reference may name, in ElementKind's order, whether it may name
    // none and whether it may reach into descendant instances.
    std::span<const vehicle_project::ElementKind> referenced_kinds{};
    bool may_name_none{false};
    bool references_subsystems{false};
    std::optional<configuration::FrameUse> frame_use{};
    // A token's choices or a time table's interpolation methods.
    std::span<const std::string_view> choices{};
    std::span<const PropertyTitle> choice_titles{};
    // When true, choices are presets and follow_style. Any #RRGGBB is also valid.
    bool color_swatches{};
    std::span<const PropertyTitle> component_titles{};
    // A time input whose derivative is also used names that derivative.
    std::optional<PropertyTitle> derivative_title{};
    // A damper curve's row fields, in the order a row states them. Empty for any
    // other property.
    std::span<const CurveRowField> row_fields{};
    // The section the property is shown in; consecutive properties of one
    // section form it. Absent for a property shown in none.
    std::optional<Title> section{};
};

struct PropertyReading {
    PropertyDescription description;
    // An unset setting, such as gravity, has no value.
    std::optional<PropertyValue> value;
};

[[nodiscard]] bool CanRemoveSubject(const PropertySubject& subject);

// A read-only link from an element's properties to the settings that apply to it.
struct SubjectLink {
    Title title;
    PropertySubject subject;
};

[[nodiscard]] std::optional<SubjectLink> ElementPropertyLink(vehicle_project::ElementKind kind);

// Properties declared by the kind, including its initial state where applicable.
[[nodiscard]] std::span<const PropertyDescription> DescribeElementProperties(
    vehicle_project::ElementKind kind);

// Descriptions for creating elements in the given reference frame.
[[nodiscard]] std::vector<PropertyDescription> DescribeElementProperties(
    vehicle_project::ElementKind kind, vehicle_project::InitialStateReferenceFrame frame);

// The properties of `settings`, in the order described above, whether or not
// a project holds them.
[[nodiscard]] std::span<const PropertyDescription> DescribeSettingsProperties(
    ProjectSettings settings);

// The description of the property of `kind` named `property_name`, among those
// DescribeElementProperties gives, or a sentence saying the kind has no such
// property.
[[nodiscard]] std::expected<const PropertyDescription*, std::string> DescribeElementProperty(
    vehicle_project::ElementKind kind, std::string_view property_name);

struct TimeCurvePlot {
    using Point = std::array<double, 2>;
    std::vector<Point> values;
    std::vector<Point> nodes;
    std::vector<std::vector<Point>> derivative_segments;
    std::vector<Point> derivative_endpoints;
};

// Sample one draft without looking up the element or changing the project. A null
// range shows the entire table. A constant needs no time axis.
[[nodiscard]] std::variant<forces::TimeFunctionSample, TimeCurvePlot> PreviewTimeValue(
    const forces::TimeValue& input, const std::string& field, bool with_derivative,
    std::optional<std::array<double, 2>> range, std::size_t pixel_width);

// The description of the property of `subject` named `property_name`: for an
// element, its kind's (DescribeElementProperty); for settings, theirs. Or a
// sentence saying the subject has no such property.
[[nodiscard]] std::expected<const PropertyDescription*, std::string> DescribeSubjectProperty(
    const PropertySubject& subject, std::string_view property_name);

// The names of the project's elements of `kind`, in the order their records
// declare them. A contact kind has none while the project has no contact
// record.
[[nodiscard]] std::vector<std::string> CollectElementNames(
    const vehicle_project::VehicleProject& project, vehicle_project::ElementKind kind);

// The choices of one reference field, relative to the model that declares it.
[[nodiscard]] std::vector<vehicle_project::ElementReference> ReferenceCandidates(
    const vehicle_project::VehicleProject& project, const std::string& owner,
    const PropertyDescription& property);

// Every property of one subject with its current value and whether it can be
// edited now, in the order described above.
//
// Throws std::invalid_argument, naming the subject, when the project contains
// no such element or lacks the track or contact record that owns the settings.
[[nodiscard]] std::vector<PropertyReading> ReadSubjectProperties(
    const vehicle_project::VehicleProject& project, const PropertySubject& subject);

}  // namespace orvd::vehicle_project_editing
