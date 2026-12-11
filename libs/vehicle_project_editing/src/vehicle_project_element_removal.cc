#include "vehicle_project_element_removal.h"

#include <algorithm>
#include <cstddef>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_properties.h"
#include "vehicle_project_element_references.h"
#include "vehicle_project_records_following_elements.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;

// A display carrier names the body of a carrier with a remaining wheel position.
std::set<std::string> BodiesWithWheelPositions(const VehicleProject& project) {
    std::set<std::string> bodies;
    if (const auto* declaration = RootContactDeclaration(project);
        project.visual_definition && declaration) {
        for (const auto& carrier : declaration->carriers) {
            if (std::ranges::find(
                    declaration->interfaces, carrier.carrier_name,
                    &configuration::VehicleContactInterfaceDeclaration::carrier_name) !=
                declaration->interfaces.end()) {
                bodies.insert(carrier.body_name);
            }
        }
    }
    return bodies;
}

}  // namespace

std::expected<std::vector<ElementReference>, SubjectEditRefusal> CollectElementsRemovedWith(
    const VehicleProject& project, const PropertySubject& subject) {
    std::vector<ElementReference> removed;
    if (const auto* element = std::get_if<ElementReference>(&subject)) {
        if (!std::ranges::contains(CollectElementNames(project, element->kind), element->name)) {
            return std::unexpected(SubjectEditRefusal{
                subject, std::nullopt, "this project contains no " + vehicle_project::DescribeElement(*element)});
        }
        if (element->kind == vehicle_project::ElementKind::kVisualAxes) {
            return std::unexpected(SubjectEditRefusal{
                subject, std::nullopt, "visual axes follow their body and are read-only"});
        }
        removed.push_back(*element);
    } else {
        removed = CollectSubsystemDependents(project, std::get<InstanceSubject>(subject).path);
    }
    for (std::size_t next = 0; next < removed.size(); ++next) {
        for (ElementReference& referring : CollectReferringElements(project, removed[next])) {
            if (std::ranges::find(removed, referring) == removed.end()) {
                removed.push_back(std::move(referring));
            }
        }
    }
    std::vector<ElementReference> ordered;
    for (const auto kind : vehicle_project::kElementKinds) {
        if (std::ranges::contains(removed, kind, &ElementReference::kind)) {
            for (auto& name : CollectElementNames(project, kind)) {
                ElementReference element{kind, std::move(name)};
                if (std::ranges::contains(removed, element))
                    ordered.push_back(std::move(element));
            }
        }
    }
    return ordered;
}

void RemoveElements(VehicleProject& project, std::span<const ElementReference> elements) {
    const auto* contact = RootContactDeclaration(project);
    const bool had_contact_elements =
        contact && (!contact->carriers.empty() || !contact->interfaces.empty());
    const auto before = BodiesWithWheelPositions(project);
    for (const ElementReference& element : elements) {
        vehicle_project::VisitElementKind(
            element.kind, [&project, &element]<typename KindRecords>(KindRecords) {
                std::erase_if(*KindRecords::Records(project), [&element](const auto& record) {
                    return record.*KindRecords::kElementName == element.name;
                });
            });
        RemoveRecordsFollowingElement(project, element);
    }
    if (!before.empty()) {
        const auto after = BodiesWithWheelPositions(project);
        for (const std::string& body_name : before) {
            if (!after.contains(body_name)) {
                RemoveVisualCarrierBinding(*project.visual_definition, body_name);
            }
        }
    }
    if (had_contact_elements && contact->carriers.empty() && contact->interfaces.empty()) {
        if (auto settings = vehicle_project::RootContactSettings(project))
            project.unpaired_contact = std::move(*settings);
        else
            project.unpaired_contact = std::monostate{};
        project.contact_record.reset();
        // The declaration superseded the mechanical station list while it was present.
        project.vehicle_definition.mechanical_track_station_layout
            .wheel_pair_station_reference_body_names.clear();
    }
}

}  // namespace orvd::vehicle_project_editing::internal
