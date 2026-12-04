#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Resolve declarations and initial values from one runnable document. Object
// addresses in the result are relative to the root and keep their '/' separators.
[[nodiscard]] configuration::MechanicalAssemblyInput ResolveProjectAssemblyInput(
    const ProjectDocument& document,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity);

// Resolve the same model when the caller supplies the root physical settings.
[[nodiscard]] configuration::MechanicalAssemblyInput ResolveProjectAssemblyInput(
    const SubsystemDefinition& model, double gravity_meters_per_second_squared,
    std::optional<configuration::MechanicalAssemblyTrack> track,
    std::optional<configuration::MechanicalContactSettings> contact);

}  // namespace orvd::vehicle_project
