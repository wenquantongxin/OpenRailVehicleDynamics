#include "vehicle_project_records_following_elements.h"

#include <algorithm>
#include <vector>

#include "orvd/vehicle_project/vehicle_project_element_kind_records.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

using vehicle_project::ElementGroup;
using vehicle_project::ElementKind;
using vehicle_project::ElementReference;
using vehicle_project::VehicleProject;

void RenameGroupMembers(std::vector<ElementGroup>& groups, const ElementReference& element,
                        const std::string& new_name) {
    for (ElementGroup& group : groups) {
        for (ElementReference& member : group.members) {
            if (member == element) {
                member.name = new_name;
            }
        }
        RenameGroupMembers(group.subgroups, element, new_name);
    }
}

void RemoveGroupMembers(std::vector<ElementGroup>& groups, const ElementReference& element) {
    for (ElementGroup& group : groups) {
        std::erase(group.members, element);
        RemoveGroupMembers(group.subgroups, element);
    }
}

}  // namespace

void RenameRecordsFollowingElement(VehicleProject& project, const ElementReference& element,
                                   const std::string& new_name) {
    RenameGroupMembers(project.element_groups, element, new_name);
    vehicle_project::VisitElementKind(element.kind, [&]<typename KindRecords>(KindRecords) {
        if constexpr (vehicle_project::KindWithInitialRecord<KindRecords>) {
            for (auto& initial : project.initial_state.*KindRecords::kInitialRecords) {
                if (initial.*KindRecords::kInitialName == element.name) {
                    initial.*KindRecords::kInitialName = new_name;
                }
            }
        }
    });
    if (project.visual_definition && element.kind == ElementKind::kContactInterface) {
        RenameVisualInterfaceLabel(*project.visual_definition, element.name, new_name);
    }
    if (element.kind != ElementKind::kRigidBody) {
        return;
    }
    const auto rename = [&element, &new_name](std::string& body_name) {
        if (body_name == element.name) {
            body_name = new_name;
        }
    };
    auto& layout = project.vehicle_definition.mechanical_track_station_layout;
    std::ranges::for_each(layout.wheel_pair_station_reference_body_names, rename);
    if (project.visual_definition) {
        RenameVisualBodyReferences(*project.visual_definition, element.name, new_name);
    }
}

template <typename Kind>
void EraseInitialRecord(VehicleProject& project, const std::string& name) {
    std::erase_if(project.initial_state.*Kind::kInitialRecords,
                  [&](const auto& record) { return record.*Kind::kInitialName == name; });
}

void RemoveRecordsFollowingElement(VehicleProject& project, const ElementReference& element) {
    RemoveGroupMembers(project.element_groups, element);
    vehicle_project::VisitElementKind(element.kind, [&]<typename KindRecords>(KindRecords) {
        if constexpr (vehicle_project::KindWithInitialRecord<KindRecords>) {
            EraseInitialRecord<KindRecords>(project, element.name);
        }
    });
    if (project.visual_definition && element.kind == ElementKind::kContactInterface) {
        RemoveVisualInterfaceLabel(*project.visual_definition, element.name);
    }
    if (element.kind != ElementKind::kRigidBody) {
        return;
    }
    std::erase(project.vehicle_definition.mechanical_track_station_layout
                   .wheel_pair_station_reference_body_names,
               element.name);
    if (project.visual_definition) {
        RemoveVisualBodyReferences(*project.visual_definition, element.name);
    }
}

void RemoveFreeBodyInitialState(VehicleProject& project, const std::string& body_name) {
    EraseInitialRecord<vehicle_project::ElementKindRecords<ElementKind::kRigidBody>>(project,
                                                                                     body_name);
}

}  // namespace orvd::vehicle_project_editing::internal
