#include "vehicle_project_element_property_assignment.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_definition_validation.h"
#include "vehicle_project_element_name_spaces.h"
#include "vehicle_project_element_property_tables.h"
#include "vehicle_project_orientation_property_values.h"
#include "vehicle_project_property_edit_value_checks.h"
#include "vehicle_project_records_following_elements.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;

// Whether every number a value holds is finite.
bool AllFinite(double number) {
    return std::isfinite(number);
}
bool AllFinite(const Eigen::Vector3d& vector) {
    return vector.allFinite();
}
bool AllFinite(const SaturatedPiecewiseLinearDamperCurve& curve) {
    return std::ranges::all_of(
        curve,
        [](const forces::SaturatedPiecewiseLinearDamperPoint& point) {
            return std::isfinite(point.relative_velocity_meters_per_second) &&
                   std::isfinite(point.force_newtons);
        });
}

// One property edit of one element: what the assignments below share. The
// value already holds the property's value kind.
template <typename Record>
struct MemberEdit {
    VehicleProject& project;
    const ElementReference& element;
    Record& record;
    const PropertyDescription& property;
    std::string quoted_property_name;
};

// A number, a 3-vector or a curve is written as given when every number in it
// is finite.
template <typename Record, typename Value>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              Value Record::* member, const PropertyValue& value) {
    const Value& given = std::get<Value>(value);
    if (!AllFinite(given)) {
        return std::unexpected(edit.quoted_property_name + " must be finite");
    }
    edit.record.*member = given;
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              forces::TimeValue Record::* member,
                                              const PropertyValue& value) {
    auto& input = edit.record.*member;
    const auto field = vehicle_project::DescribeElement(edit.element) + "." +
                       std::string(edit.property.name);
    // A plain number may come from a client that has never seen the current table.
    const auto* number = std::get_if<double>(&value);
    if (number && std::holds_alternative<forces::TimeCurve>(input))
        return std::unexpected(field + " needs explicit confirmation to replace the time "
                                       "curve with a constant");

    forces::TimeValue given = number ? forces::TimeValue{*number} : std::get<forces::TimeValue>(value);
    try {
        std::vector<double> stops;
        forces::CompiledTimeFunction check(given, field, stops);
    } catch (const std::invalid_argument& error) {
        return std::unexpected(error.what());
    }
    input = std::move(given);
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              std::optional<double> Record::* member,
                                              const PropertyValue& value) {
    const double number = std::get<double>(value);
    if (!std::isfinite(number)) {
        return std::unexpected(edit.quoted_property_name + " must be finite");
    }
    edit.record.*member = number;
    return {};
}

// A rotation matrix holds the rotation the edit's three angles give.
template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              Eigen::Matrix3d Record::* member,
                                              const PropertyValue& value) {
    const std::expected<Eigen::Matrix3d, std::string> rotation =
        RotationGivenByEdit(edit.property.name, std::get<PropertyOrientation>(value));
    if (!rotation.has_value()) {
        return std::unexpected(rotation.error());
    }
    edit.record.*member = *rotation;
    return {};
}

// The element's own name: a rename, which every reference to the element and
// every record following it take part in.
template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              std::string Record::* member,
                                              const PropertyValue& value) {
    const std::string& new_name = std::get<ElementOwnName>(value).name;
    std::string& name = edit.record.*member;
    if (new_name == name) {
        return {};
    }
    const std::expected<void, std::string> available =
        RequireNameAvailable(edit.project, edit.element.kind, new_name);
    if (!available.has_value()) {
        return available;
    }
    RenameRecordsFollowingElement(edit.project, edit.element, new_name);
    name = new_name;
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              TextMember<Record> text, const PropertyValue& value) {
    edit.record.*text.member = std::get<PropertyText>(value).text;
    return {};
}

// Validate all references together. Two rows may exchange the elements they name.
std::expected<void, std::string> AssignRows(const VehicleProject& project,
                                            const PropertyDescription& property,
                                            const ReferenceNumberRows& rows,
                                            ReferenceNumberRows& destination) {
    const auto candidates = ReferenceCandidates(project, {}, property);
    auto error = configuration::internal::CheckCouplingTerms(rows, [&](const std::string& name) {
        return std::ranges::contains(candidates, name, &ElementReference::name);
    });
    if (error) {
        auto location = QuotePropertyName(property.name);
        if (error->index)
            location += " row " + std::to_string(*error->index + 1);
        else if (rows.empty())
            location += " (no rows given)";
        else if (rows.size() == 1)
            location += " row 1";
        else
            location += " rows 1 to " + std::to_string(rows.size());
        return std::unexpected(location + " " + error->reason);
    }
    destination = rows;
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(
    const MemberEdit<Record>& edit, const ReferenceMember<Record, ReferenceNumberRows>& reference,
    const PropertyValue& value) {
    return AssignRows(edit.project, edit.property, std::get<ReferenceNumberRows>(value),
                      edit.record.*reference.member);
}

// A reference must name an element of a kind it may name, or name none where
// it may.
template <typename Record, typename Name>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              const ReferenceMember<Record, Name>& reference,
                                              const PropertyValue& value) {
    const std::optional<std::string>& named = std::get<ReferencedElementName>(value).name;
    if (!named.has_value()) {
        if constexpr (std::is_same_v<Name, std::optional<std::string>>) {
            edit.record.*reference.member = std::nullopt;
            return {};
        } else {
            return std::unexpected(edit.quoted_property_name + " must name a " +
                                   DescribeReferencedKinds(reference.referenced_kinds) +
                                   "; it cannot name none");
        }
    }
    const auto candidates = ReferenceCandidates(edit.project, {}, edit.property);
    if (!std::ranges::contains(candidates, *named, &ElementReference::name)) {
        if (reference.frame_use)
            return std::unexpected(edit.quoted_property_name + " " +
                                   configuration::FrameReferenceError(*reference.frame_use, *named));
        return std::unexpected(
            edit.quoted_property_name + " names '" + *named + "', and this project has no " +
            DescribeReferencedKinds(reference.referenced_kinds) + " of that name");
    }
    edit.record.*reference.member = *named;
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              VisualColorMember<Record> color,
                                              const PropertyValue& value) {
    const auto& given = std::get<PropertyToken>(value).token;
    if (given == kFollowStyle) {
        (edit.record.*color.member).reset();
        return {};
    }
    auto rgb = vehicle_project::ParseVisualColor(given);
    if (!rgb)
        return std::unexpected(edit.quoted_property_name +
                               " must be 'follow_style' or an RGB string like #1890A4 (#RRGGBB)");
    edit.record.*color.member = std::move(rgb);
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              const TextTokenMember<Record>& token,
                                              const PropertyValue& value) {
    const std::string& given = std::get<PropertyToken>(value).token;
    if (std::ranges::find(token.tokens, given) == token.tokens.end()) {
        return std::unexpected(RefuseTokenOutsideChoices(edit.property.name, token.tokens, given));
    }
    edit.record.*token.member = given;
    return {};
}

template <typename Record, typename Value>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              const ValueTokenMember<Record, Value>& token,
                                              const PropertyValue& value) {
    const std::string& given = std::get<PropertyToken>(value).token;
    const auto chosen = std::ranges::find(token.tokens, given);
    if (chosen == token.tokens.end()) {
        return std::unexpected(RefuseTokenOutsideChoices(edit.property.name, token.tokens, given));
    }
    edit.record.*token.member =
        token.values[static_cast<std::size_t>(chosen - token.tokens.begin())];
    return {};
}

template <typename Record>
std::expected<void, std::string> AssignMember(const MemberEdit<Record>& edit,
                                              Eigen::Quaterniond Record::* member,
                                              const PropertyValue& value) {
    const auto rotation =
        RotationGivenByEdit(edit.property.name, std::get<PropertyOrientation>(value));
    if (!rotation)
        return std::unexpected(rotation.error());
    edit.record.*member = Eigen::Quaterniond(*rotation);
    return {};
}

template <typename KindRecords>
std::expected<ElementReference, SubjectEditRefusal> Assign(VehicleProject& project,
                                                           const ElementReference& element,
                                                           std::string_view property_name,
                                                           const PropertyValue& value) {
    using Record = typename KindRecords::Record;
    const auto refuse = [&element, property_name](std::string reason) {
        return std::unexpected(
            SubjectEditRefusal{element, std::string(property_name), std::move(reason)});
    };
    Record* const record = vehicle_project::FindElementRecord<KindRecords>(project, element.name);
    if (record == nullptr) {
        return refuse("this project contains no " + vehicle_project::DescribeElement(element));
    }
    const std::expected<const PropertyDescription*, std::string> described =
        DescribeElementProperty(element.kind, property_name);
    if (!described.has_value()) {
        return refuse(described.error());
    }
    const PropertyDescription& description = **described;
    const std::expected<void, std::string> editable_with_its_kind =
        RequireEditableAndGivenItsValueKind(description, value);
    if (!editable_with_its_kind.has_value()) {
        return refuse(editable_with_its_kind.error());
    }

    std::expected<void, std::string> assigned =
        std::unexpected(vehicle_project::DescribeElement(element) + " has no property '" +
                        std::string(property_name) + "'");
    VisitPropertyRecords<KindRecords>(project, *record, [&](auto& owner) {
        using Owner = std::remove_cvref_t<decltype(owner)>;
        const auto& table = kRecordProperties<Owner>;
        const auto property = std::ranges::find_if(
            table, [&](const auto& entry) { return entry.name == property_name; });
        if (property != table.end()) {
            const MemberEdit<Owner> edit{project, element, owner, description,
                                         QuotePropertyName(property_name)};
            assigned =
                std::visit([&](const auto& member) { return AssignMember(edit, member, value); },
                           property->member);
        }
    });
    if (!assigned.has_value()) {
        return refuse(assigned.error());
    }
    return ElementReference{element.kind, record->*KindRecords::kElementName};
}

}  // namespace

std::string DescribeReferencedKinds(std::span<const ElementKind> referenced_kinds) {
    std::string described;
    for (const ElementKind kind : referenced_kinds) {
        described += (described.empty() ? "" : " or ") +
                     std::string(vehicle_project::DescribeElementKind(kind));
    }
    return described;
}

std::expected<ElementReference, SubjectEditRefusal> AssignElementProperty(
    VehicleProject& project, const ElementReference& element, std::string_view property_name,
    const PropertyValue& value) {
    return vehicle_project::VisitElementKind(element.kind, [&]<typename KindRecords>(KindRecords) {
        return Assign<KindRecords>(project, element, property_name, value);
    });
}

}  // namespace orvd::vehicle_project_editing::internal
