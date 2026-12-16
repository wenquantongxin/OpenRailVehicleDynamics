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

// Take what was found for the input that this project resolves to. Every record goes
// by its full address to the instance that declares its object.
void RecordPreload(
    VehicleProject& project,
    const std::vector<configuration::TranslationalSpringDamperNominalForce>& nominal_forces,
    const std::vector<configuration::PointToPointHystereticSpringNominalForce>& axial_nominal_forces,
    const std::vector<configuration::WheelPairTargetSupportForces>& support_forces);
// Positions, velocities, internal forces and wheel loads. Nominal forces stay.
void RecordRunningStart(VehicleProject& project,
                        const configuration::MechanicalAssemblyInput& start);

}  // namespace orvd::vehicle_project
