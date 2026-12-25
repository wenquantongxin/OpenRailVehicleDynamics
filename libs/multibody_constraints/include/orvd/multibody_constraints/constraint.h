#pragma once

#include <variant>

#include "orvd/multibody_constraints/frame_pair_constraint.h"

namespace orvd::multibody_constraints {

// One declaration in the order in which its equations and reactions are reported.
using Constraint = std::variant<FramePairConstraint>;

}  // namespace orvd::multibody_constraints
