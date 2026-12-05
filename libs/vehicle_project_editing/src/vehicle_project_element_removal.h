#pragma once

#include <expected>
#include <span>
#include <vector>

#include "orvd/vehicle_project/vehicle_project.h"
#include "orvd/vehicle_project_editing/vehicle_project_subject_edit_refusal.h"

namespace orvd::vehicle_project_editing::internal {

// The selected element (if any) and the elements that refer to it or to the
// selected instance, including transitive dependents, in outline order.
[[nodiscard]] std::expected<std::vector<vehicle_project::ElementReference>, SubjectEditRefusal>
CollectElementsRemovedWith(const vehicle_project::VehicleProject& project,
                           const PropertySubject& subject);

// Removes `elements` and the records following each of them.
void RemoveElements(vehicle_project::VehicleProject& project,
                    std::span<const vehicle_project::ElementReference> elements);

}  // namespace orvd::vehicle_project_editing::internal
