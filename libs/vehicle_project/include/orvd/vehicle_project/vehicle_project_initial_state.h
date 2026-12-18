#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// A wheel-rail start-up needs a line on which to place its carriers and rails.
void RequireTrackForContactStartup(const VehicleProject& project);

// Imports the resolved state. Vehicle, wheel and contact strategy must match, and so must the
// rail profile of the track, if the project has one.
void ImportInitialState(VehicleProject& project, const configuration::ResolvedStartupState& state);

// Takes over the initial values of an input that this project resolved to. Every record goes
// by its full address to the instance that declares its object.
void RecordInitialValues(VehicleProject& project,
                         const configuration::MechanicalAssemblyInput& input);

}  // namespace orvd::vehicle_project
