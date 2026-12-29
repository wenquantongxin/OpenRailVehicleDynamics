#pragma once

#include <cstddef>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "orvd/configuration/vehicle_definition.h"

namespace orvd::configuration::internal {

// Torque roles reference the origins of bodies declared in this mechanical block.
void RequireActiveTorqueBodyReferences(const VehicleDefinition& vehicle,
                                      const forces::ActiveTorqueCoupleDefinition& couple,
                                      const std::string& path);

void RequireTyreBodyReference(const VehicleDefinition& vehicle,
                              const forces::TyreRoadContactDefinition& tyre,
                              const std::string& path);

bool HasSingleCoordinateJoint(const VehicleDefinition& vehicle, const std::string& name);

const VehicleRevoluteJointDefinition& RequireForceRevoluteJoint(
    const VehicleDefinition& vehicle, const VehicleRevoluteSpringDamperDefinition& element,
    const std::string& path);

// File diagnostics use the zero-based index and member name. An editor
// numbers rows from one. No index means the whole list is at fault.
struct CouplingTermsError {
    std::optional<std::size_t> index;
    std::string_view member;
    std::string reason;
};

std::optional<CouplingTermsError> CheckCouplingTerms(
    std::span<const VehicleCoordinateCouplingTermDefinition> terms,
    const std::function<bool(const std::string&)>& names_single_coordinate_joint);

// The declaring instance supplies the scope in which a term names a joint.
void RequireCoordinateCoupling(
    const VehicleCoordinateCouplingDefinition& coupling, const std::string& path,
    const std::function<bool(const std::string&)>& names_single_coordinate_joint);

// Checks identities, declared references, force names and station layout before
// assembly. Finite unfinished records may be encoded without this check.
void RequireVehicleDefinitionDeclarationInvariants(const VehicleDefinition& vehicle,
                                                   const std::string& path);

// Applies the declaration and parameter restrictions of formal vehicle files.
// Shape, type and finite-number checks belong to the JSON decoder.
void RequireVehicleDefinitionInvariants(const VehicleDefinition& vehicle, const std::string& path);

}  // namespace orvd::configuration::internal
