#include "vehicle_project_element_creation.h"

#include <algorithm>
#include <optional>
#include <span>
#include <string_view>
#include <utility>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "vehicle_project_element_name_spaces.h"
#include "vehicle_project_element_property_assignment.h"
#include "vehicle_project_element_property_tables.h"

namespace orvd::vehicle_project_editing::internal {

std::expected<vehicle_project::ElementReference, SubjectEditRefusal> CreateElement(
    vehicle_project::VehicleProject& project, vehicle_project::ElementKind kind,
    const std::string& name, const PropertyValuesByName& properties) {
    const vehicle_project::ElementReference element{kind, name};
    const auto refuse = [&element](std::optional<std::string> property_name, std::string reason) {
        return std::unexpected(
            SubjectEditRefusal{element, std::move(property_name), std::move(reason)});
    };
    const std::string kind_description(vehicle_project::DescribeElementKind(kind));
    const std::span<const PropertyDescription> descriptions = DescribeElementProperties(kind);

    if (kind == vehicle_project::ElementKind::kVisualAxes) {
        return refuse(std::nullopt, "visual axes follow their body and are read-only");
    }
    if (IsVisualPart(kind) && !project.visual_definition) {
        project.visual_definition.emplace();
    }
    // A kind whose records live in an optional record names that record.
    const auto missing_container = vehicle_project::VisitElementKind(
        kind, [&project]<typename KindRecords>(KindRecords) -> std::optional<std::string_view> {
            if constexpr (requires { KindRecords::kContainerDescription; }) {
                if (KindRecords::Records(project) == nullptr)
                    return KindRecords::kContainerDescription;
            }
            return std::nullopt;
        });
    if (missing_container) {
        return refuse(std::nullopt, "a " + kind_description + " belongs to " +
                                        std::string(*missing_container) + ", which has not been provided");
    }
    // The element's own name is the one property every kind has exactly one
    // of.
    const auto own_name = std::ranges::find(descriptions, PropertyValueKind::kElementName,
                                            &PropertyDescription::value_kind);
    const std::expected<void, std::string> available = RequireNameAvailable(project, kind, name);
    if (!available.has_value()) {
        return refuse(std::string(own_name->name), available.error());
    }
    for (const auto& [property_name, value] : properties) {
        const std::expected<const PropertyDescription*, std::string> described =
            DescribeElementProperty(kind, property_name);
        if (!described.has_value()) {
            return refuse(property_name, described.error());
        }
        if ((*described)->value_kind == PropertyValueKind::kElementName) {
            return refuse(property_name,
                          "the element is named by the name it is created with, not by '" +
                              property_name + "' among its properties");
        }
    }
    for (const PropertyDescription& description : descriptions) {
        if (!description.referenced_kinds.empty() && !description.may_name_none &&
            !properties.contains(description.name)) {
            return refuse(std::string(description.name),
                          "'" + std::string(description.name) + "' must be given: a " +
                              kind_description + " names a " +
                              DescribeReferencedKinds(description.referenced_kinds));
        }
    }

    return vehicle_project::VisitElementKind(
        kind,
        [&]<typename Kind>(
            Kind) -> std::expected<vehicle_project::ElementReference, SubjectEditRefusal> {
            typename Kind::Record record{};
            record.*Kind::kElementName = name;
            if constexpr (std::is_same_v<typename Kind::Record, forces::TyreRoadContactDefinition>) {
                record.longitudinal_friction = 1.0;
                record.lateral_friction = 1.0;
            }
            if constexpr (requires { record.part_order; }) {
                record.part_order = NextVisualPartOrder(*project.visual_definition);
            }
            if constexpr (requires { record.constraint_order; }) {
                record.constraint_order = NextConstraintOrder(project.vehicle_definition);
            }
            if constexpr (requires { record.force_element_order; }) {
                record.force_element_order = NextForceElementOrder(project.vehicle_definition);
            }
            auto& created = Kind::Records(project)->emplace_back(std::move(record));
            const auto assign_given =
                [&](const auto& table) -> std::expected<void, SubjectEditRefusal> {
                for (const auto& property : table) {
                    const auto given = properties.find(property.name);
                    if (given != properties.end()) {
                        const auto assigned =
                            AssignElementProperty(project, element, property.name, given->second);
                        if (!assigned) {
                            return std::unexpected(assigned.error());
                        }
                    }
                }
                return {};
            };
            if (auto assigned = assign_given(kRecordProperties<typename Kind::Record>); !assigned) {
                return std::unexpected(assigned.error());
            }
            if constexpr (requires { created.parameters; }) {
                if (auto assigned = assign_given(kRecordProperties<decltype(created.parameters)>);
                    !assigned) {
                    return std::unexpected(assigned.error());
                }
            }
            if constexpr (vehicle_project::KindWithInitialRecord<Kind>) {
                vehicle_project::AddDefaultInitialRecord<Kind>(project, created);
                if (auto assigned = assign_given(kRecordProperties<typename Kind::InitialRecord>);
                    !assigned) {
                    return std::unexpected(assigned.error());
                }
            }
            return element;
        });
}

}  // namespace orvd::vehicle_project_editing::internal
