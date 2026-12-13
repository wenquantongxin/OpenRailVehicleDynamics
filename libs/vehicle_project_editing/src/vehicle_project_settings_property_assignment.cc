#include "vehicle_project_settings_property_assignment.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>

#include "configuration_identifier_validation.h"
#include "simulation_settings_editing.h"
#include "vehicle_project_property_edit_value_checks.h"
#include "vehicle_project_settings_property_tables.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::VehicleProject;

// A number is written as given when it is finite; a number absent until it is
// stated is stated so. Nothing here judges a settings number further: the
// check judges what it covers, and a run what it assembles.
template <typename Record, typename Number>
std::expected<bool, std::string> AssignSettingsMember(
    Record& record, std::string_view property_name,
    const SettingsRecordMember<Record, Number>& member, const PropertyValue& value) {
    const double given = std::get<double>(value);
    if (!std::isfinite(given)) {
        return std::unexpected(QuotePropertyName(property_name) + " must be finite");
    }
    member.write(record, given);
    return true;
}

template <typename Record>
std::expected<bool, std::string> AssignSettingsMember(
    Record& record, std::string_view property_name, const SettingsIdentifierMember<Record>& member,
    const PropertyValue& value) {
    const auto& text = std::get<PropertyText>(value).text;
    if (!text.empty()) {
        try {
            configuration::internal::RequireConfigurationIdentifier(
                text, QuotePropertyName(property_name), "configuration identifier");
        } catch (const std::invalid_argument& error) {
            return std::unexpected(error.what());
        }
    }
    member.write(record, text);
    return true;
}

template <typename Record>
std::expected<bool, std::string> AssignSettingsMember(Record& record, std::string_view,
                                                      const SettingsSeedMember<Record>& member,
                                                      const PropertyValue& value) {
    try {
        member.write(record,
                     vehicle_project::ParseRealizationSeed(std::get<PropertyText>(value).text));
        return true;
    } catch (const std::invalid_argument& error) {
        return std::unexpected(error.what());
    }
}

template <typename Record>
std::expected<bool, std::string> AssignSettingsMember(
    Record& record, std::string_view, const ConvertedSettingsMember<Record, std::string>& member,
    const PropertyValue& value) {
    try {
        member.write(record, std::get<PropertyText>(value).text);
        return true;
    } catch (const std::invalid_argument& error) {
        return std::unexpected(error.what());
    }
}

// A token must be one of its choices.
template <typename Record, typename Value, typename Access>
std::expected<bool, std::string> AssignSettingsMember(
    Record& record, std::string_view property_name,
    const SettingsTokenMember<Record, Value, Access>& token, const PropertyValue& value) {
    const std::string& given = std::get<PropertyToken>(value).token;
    const auto chosen = std::ranges::find(token.tokens, given);
    if (chosen == token.tokens.end()) {
        return std::unexpected(RefuseTokenOutsideChoices(property_name, token.tokens, given));
    }
    const auto choice = token.values[static_cast<std::size_t>(chosen - token.tokens.begin())];
    if constexpr (std::is_same_v<Access, SettingsSelection<Record, Value>>) {
        return token.member.write(record, choice);
    } else {
        token.member.write(record, choice);
        return true;
    }
}

template <typename Records>
std::expected<bool, SubjectEditRefusal> Assign(VehicleProject& project, ProjectSettings settings,
                                               std::string_view property_name,
                                               const PropertyValue& value) {
    using Record = typename Records::Record;
    const auto refuse = [settings, property_name](std::string reason) {
        return std::unexpected(
            SubjectEditRefusal{settings, std::string(property_name), std::move(reason)});
    };
    Record* const record = Records::RecordIn(project);
    if (const auto missing = internal::MissingSettingsRecord<Records>(record)) {
        return refuse(*missing);
    }
    const std::expected<const PropertyDescription*, std::string> described =
        DescribeSubjectProperty(settings, property_name);
    if (!described.has_value()) {
        return refuse(described.error());
    }
    const std::expected<void, std::string> editable_with_its_kind =
        RequireEditableAndGivenItsValueKind(**described, value);
    if (!editable_with_its_kind.has_value()) {
        return refuse(editable_with_its_kind.error());
    }

    // The settings' descriptions list their table's properties in its order,
    // and an editable description is an editable member's.
    const auto index =
        static_cast<std::size_t>(*described - DescribeSettingsProperties(settings).data());
    const auto& property = kSettingsProperties<Records>[index];
    if (!property.available(*record) || (property.applies && !property.applies(ProjectIntegrationStates(project)))) {
        return refuse(QuotePropertyName(property_name) + " is not available in this project");
    }
    const std::expected<bool, std::string> assigned = std::visit(
        [record, property_name, &value](const auto& member) {
            return AssignSettingsMember(*record, property_name, member, value);
        },
        std::get<EditableSettingsMember<Record>>(property.member));
    if (!assigned.has_value()) {
        return refuse(assigned.error());
    }
    return *assigned;
}

}  // namespace

std::expected<bool, SubjectEditRefusal> AssignSettingsProperty(VehicleProject& project,
                                                               ProjectSettings settings,
                                                               std::string_view property_name,
                                                               const PropertyValue& value) {
    return VisitProjectSettings(settings, [&]<typename Records>(Records) {
        return Assign<Records>(project, settings, property_name, value);
    });
}

}  // namespace orvd::vehicle_project_editing::internal
