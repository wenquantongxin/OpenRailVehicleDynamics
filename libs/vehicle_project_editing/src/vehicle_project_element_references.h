#pragma once

#include <optional>
#include <string>
#include <vector>

#include "orvd/vehicle_project/vehicle_project.h"

// Which elements name which, read from the references the property tables
// state (vehicle_project_element_property_tables.h). A reference names an element when the
// element's kind is one the reference may name and its name is the one the
// reference holds; the name spaces make that one element at most.

namespace orvd::vehicle_project_editing::internal {

// Full addresses of the elements holding a reference to the target, each once.
[[nodiscard]] std::vector<vehicle_project::ElementReference> CollectReferringElements(
    const vehicle_project::VehicleProject& project,
    const vehicle_project::ElementReference& target);

// The elements holding a reference that names `target` and may not name an
// element of `kind`, each once: those a replacement of `target` of that kind
// would leave naming nothing they may name.
[[nodiscard]] std::vector<vehicle_project::ElementReference> CollectReferringElementsUnableToName(
    const vehicle_project::VehicleProject& project, const vehicle_project::ElementReference& target,
    vehicle_project::ElementKind kind);

// Run outputs address joints from the root and do not own the referenced elements.
void UpdateJointReactionReferences(vehicle_project::VehicleProject& project, const std::string& address,
                                   std::optional<vehicle_project::ElementKind> kind,
                                   const std::string* replacement = nullptr);

// Rewrite references in their declaring models, given the original and replacement addresses.
void RedirectReferences(vehicle_project::VehicleProject& project,
                        const vehicle_project::ElementReference& target,
                        const std::string& new_address);

void RedirectSubsystemReferences(vehicle_project::VehicleProject& project, const std::string& instance,
                                 const std::string& new_address);
[[nodiscard]] std::vector<vehicle_project::ElementReference> CollectSubsystemDependents(
    const vehicle_project::VehicleProject& project, const std::string& instance);

}  // namespace orvd::vehicle_project_editing::internal
