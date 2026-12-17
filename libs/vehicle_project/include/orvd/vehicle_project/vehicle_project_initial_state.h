#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// A wheel-rail start-up needs a line on which to place its carriers and rails.
void RequireTrackForContactStartup(const VehicleProject& project);

// Imports the resolved state with its rail datum. Vehicle, wheel and contact strategy must match.
void ImportInitialState(VehicleProject& project, const configuration::ResolvedStartupState& state);

// A project states a rail offset once it has wheel-rail settings. The offset belongs to
// one rail profile: that of the track, if the project has one.
void SetRailOffsetIfPresent(VehicleProject& project, double offset_meters);

// Takes over the initial values of an input that this project resolved to. Every record goes
// by its full address to the instance that declares its object. The rail offset stays.
void RecordInitialValues(VehicleProject& project,
                         const configuration::MechanicalAssemblyInput& input);

}  // namespace orvd::vehicle_project
