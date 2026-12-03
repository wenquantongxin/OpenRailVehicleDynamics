#pragma once

#include <optional>
#include <string>
#include <vector>

#include "orvd/vehicle_project_editing/vehicle_project_property_subjects.h"

// What checking a vehicle project found and where a user can correct it.
//
// A check runs, in order, the project's own invariants
// (vehicle_project::RequireVehicleProjectInvariants), generation of the
// vehicle definition (vehicle_project::GenerateVehicleDefinition), the
// declaration rules a vehicle file's definition obeys on that generated
// definition, and, unless those refused or the project states no gravity, the
// start-up-free assembly (configuration::AssembleVehicleSystem) under the
// project's gravity, including the contact declaration when one is provided.
// An embedded line is checked by constructing its geometry.
// Refusals and warnings carry the rule's own reason and the location it identifies.
// Nothing here restates or anticipates their rules, and a faulty project never
// makes a check throw. The check passes when nothing was refused.

namespace orvd::vehicle_project_editing {

// The subject identifies the affected element, settings page or sequence row,
// with a property when the rule singles one out. Both are empty for a reason alone.
struct MechanicalCheckMessage {
    std::optional<PropertySubject> subject{};
    std::optional<std::string> property_name{};
    std::string reason;
};

struct MechanicalCheckReport {
    // The first refusal from each failing step, in check order.
    std::vector<MechanicalCheckMessage> refusals{};
    std::vector<MechanicalCheckMessage> warnings{};
    std::vector<std::string> coverage_statements{};
};

}  // namespace orvd::vehicle_project_editing
