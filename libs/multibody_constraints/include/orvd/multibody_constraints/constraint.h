#pragma once

#include <variant>

#include "orvd/multibody_constraints/coordinate_coupling_constraint.h"
#include "orvd/multibody_constraints/distance_constraint.h"
#include "orvd/multibody_constraints/frame_pair_constraint.h"

namespace orvd::multibody_constraints {

// One declaration in the order in which its equations and reactions are reported.
using Constraint =
    std::variant<FramePairConstraint, DistanceConstraint, CoordinateCouplingConstraint>;

}  // namespace orvd::multibody_constraints
