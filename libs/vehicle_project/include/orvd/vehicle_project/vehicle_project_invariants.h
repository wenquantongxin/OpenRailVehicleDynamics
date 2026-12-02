#pragma once

#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

// Checks the named initial records against the elements that own them.
void RequireInitialStateInvariants(const VehicleProject& project);

// Checks the parts of a project this library owns: its initial state and grouping tree. The
// vehicle definition and the contact record belong to configuration, whose loaders and assemblies
// check them; they are not checked a second time here.
//
// Each element kind declaring initial data has one record per owner. Initial
// values must be finite; body rotations must have unit norm within the
// tolerance used for a resolved start-up state.
//
// Each group name must be non-empty and differ from its siblings'. Each member
// must name an element the project contains, a contact carrier or interface
// only while the project has a contact record, and no element may be a member
// twice, whether of one group or of two.
//
// Generation of the mechanical and contact records is independent of these checks.
//
// Throws std::invalid_argument on the first violation. The message starts with
// a path into the project, for example
// "vehicle project.element_groups['bogies'].subgroups['front'].members", and
// names the offending element, group or value.
void RequireVehicleProjectInvariants(const VehicleProject& project);

}  // namespace orvd::vehicle_project
