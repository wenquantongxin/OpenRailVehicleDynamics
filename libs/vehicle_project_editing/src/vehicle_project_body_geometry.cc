#include "vehicle_project_body_geometry.h"

#include <set>
#include <utility>

#include "vehicle_project_element_name_spaces.h"

namespace orvd::vehicle_project_editing::internal {

namespace {

using vehicle_project::VehicleProject;

std::set<std::string> BodiesWithSolidShapes(
    const std::optional<vehicle_project::VisualDefinition>& visual) {
    std::set<std::string> owners;
    if (visual) {
        const auto collect = [&owners](const auto& parts) {
            for (const auto& part : parts) {
                owners.insert(part.body_name);
            }
        };
        collect(visual->boxes);
        collect(visual->cylinders);
        collect(visual->spheres);
    }
    return owners;
}

}  // namespace

void AddDefaultCube(VehicleProject& project, const std::string& body_name) {
    if (!project.visual_definition) {
        project.visual_definition.emplace();
    }
    auto& visual = *project.visual_definition;
    const std::string base = body_name + "_cube";
    std::string name = base;
    for (int suffix = 2; ContainsElementOfKinds(project, kVisualPartKinds, name); ++suffix) {
        name = base + "_" + std::to_string(suffix);
    }
    visual.boxes.push_back({.name = std::move(name),
                            .body_name = body_name,
                            .part_order = NextVisualPartOrder(visual)});
}

bool RestoreDefaultCubes(const std::optional<vehicle_project::VisualDefinition>& before,
                         VehicleProject& edited) {
    const auto previous_owners = BodiesWithSolidShapes(before);
    const auto current_owners = BodiesWithSolidShapes(edited.visual_definition);
    bool restored = false;
    for (const auto& body : edited.vehicle_definition.rigid_bodies) {
        if (previous_owners.contains(body.name) && !current_owners.contains(body.name)) {
            AddDefaultCube(edited, body.name);
            restored = true;
        }
    }
    return restored;
}

}  // namespace orvd::vehicle_project_editing::internal
