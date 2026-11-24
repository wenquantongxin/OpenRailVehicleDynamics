#pragma once

#include <string>

#include "orvd/configuration/vehicle_definition.h"

namespace orvd::configuration::internal {

// Shared by the JSON loader and the C++ assembly entry point: VehicleDefinition
// is a public mutable record, so parsing cannot be the only check.
void RequireVehicleMechanicalTrackStationLayoutInvariants(
    const VehicleDefinition& vehicle, const std::string& origin);

}  // namespace orvd::configuration::internal
