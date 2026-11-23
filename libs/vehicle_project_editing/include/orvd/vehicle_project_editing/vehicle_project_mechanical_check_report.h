#pragma once

#include <string>
#include <vector>

// What checking a vehicle project found, in words a user can be shown.
//
// A check runs, in order, the project's own invariants
// (vehicle_project::RequireVehicleProjectInvariants), generation of the
// vehicle definition (vehicle_project::GenerateVehicleDefinition), the
// declaration rules a vehicle file's definition obeys on that generated
// definition, and, unless those refused or the project states no gravity, the
// start-up-free assembly (configuration::AssembleVehicleSystem) under the
// project's gravity, including the contact declaration when one is provided.
// Whatever a step refuses becomes a refusal carrying that step's own message;
// nothing here restates or anticipates their rules, and a faulty project never
// makes a check throw. The check passes when nothing was refused.

namespace orvd::vehicle_project_editing {

struct MechanicalCheckReport {
    // The message of each refusing step, exactly as the step stated it. Empty
    // when the check passed.
    std::vector<std::string> refusals{};

    // Non-blocking findings, such as a free body without a preview placement.
    std::vector<std::string> information{};

    std::vector<std::string> coverage_statements{};
};

}  // namespace orvd::vehicle_project_editing
