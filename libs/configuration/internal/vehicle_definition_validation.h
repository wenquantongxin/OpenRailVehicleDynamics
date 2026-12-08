#pragma once

#include <string>

#include "orvd/configuration/vehicle_definition.h"

namespace orvd::configuration::internal {

// Torque roles reference the origins of bodies declared in this mechanical block.
void RequireActiveTorqueBodyReferences(const VehicleDefinition& vehicle,
                                      const forces::ActiveTorqueCoupleDefinition& couple,
                                      const std::string& path);

void RequireTyreBodyReference(const VehicleDefinition& vehicle,
                              const forces::TyreRoadContactDefinition& tyre,
                              const std::string& path);

// Checks identities, declared references, force names and station layout before
// assembly. Finite unfinished records may be encoded without this check.
void RequireVehicleDefinitionDeclarationInvariants(const VehicleDefinition& vehicle,
                                                   const std::string& path);

// Applies the declaration and parameter restrictions of formal vehicle files.
// Shape, type and finite-number checks belong to the JSON decoder.
void RequireVehicleDefinitionInvariants(const VehicleDefinition& vehicle, const std::string& path);

}  // namespace orvd::configuration::internal
