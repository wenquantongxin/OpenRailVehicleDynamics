#pragma once

#include "orvd/vehicle_project/resolve_project_assembly_input.h"

namespace orvd::forces {
struct ForceElementValidationError;
}

namespace orvd::vehicle_project::internal {

// Independent of initial values, so an unfinished draft can still check its mechanics.
[[nodiscard]] configuration::MechanicalAssemblyInput ResolveProjectMechanicalDeclarations(
    const SubsystemDefinition& model, double gravity_meters_per_second_squared);
// Placements depend only on the model and its final initial values.
[[nodiscard]] configuration::MechanicalAssemblyInput ResolveInitializedModel(
    const SubsystemDefinition& model);
void RequireMechanicalDeclaration(const configuration::VehicleDefinition& vehicle,
                                  const configuration::VehicleContactDeclaration* contact,
                                  const std::string& instance_path);
void RequireSubsystemInvariants(const SubsystemDefinition& model, const std::string& instance_path,
                                const ProjectInitialState& resolved_state);
void RequireProjectContactRunIdentifiers(const ProjectRunSettings& run);
[[noreturn]] void ThrowProjectForceRefusal(const configuration::MechanicalAssemblyInput& input,
                                          const forces::ForceElementValidationError& error);

}  // namespace orvd::vehicle_project::internal
