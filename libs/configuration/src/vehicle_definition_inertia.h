#pragma once

#include "orvd/configuration/vehicle_definition.h"

namespace orvd::configuration::internal {

// All bodies need positive mass for the unit-inertia conversion. A free body
// also needs positive-definite rotational inertia before the parallel-axis
// shift. A constrained point mass can be valid for its admitted motion.
void RequireValidRigidBodyInertia(const VehicleRigidBodyDefinition& body);

}  // namespace orvd::configuration::internal
