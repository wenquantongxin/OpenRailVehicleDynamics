#pragma once

#include "orvd/configuration/mechanical_assembly_input.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Resolve declarations and initial values from one runnable document. Object
// addresses in the result are relative to the root and keep their '/' separators.
[[nodiscard]] configuration::MechanicalAssemblyInput ResolveProjectAssemblyInput(
    const ProjectDocument& document,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity);

}  // namespace orvd::vehicle_project
