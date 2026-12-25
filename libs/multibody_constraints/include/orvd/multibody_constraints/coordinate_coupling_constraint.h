#pragma once

#include <string>
#include <vector>

#include "orvd/multibody_model/multibody_model_handles.h"

namespace orvd::multibody_constraints {

struct CoordinateCouplingTerm {
    multibody_model::JointHandle joint;
    double coefficient{};
};

// Sum of coefficient * joint position = constant. Each revolute (radians, without
// wrapping) or prismatic (metres) joint may occur once. A single term fixes a coordinate.
// The coefficients and constant must be finite, with at least one nonzero coefficient.
//
// Divide the equation by s, its first coefficient of greatest absolute value, sign included.
// The 1e-4 start tolerance then counts in the units of that joint. The workspace multiplier
// belongs to the normalized equation. The declared equation's multiplier is that value / s.
// Each joint receives its declared coefficient times the latter, in N m or N.
struct CoordinateCouplingConstraint {
    std::string name;
    std::vector<CoordinateCouplingTerm> terms;
    double constant{};
    bool may_be_redundant{};
};

}  // namespace orvd::multibody_constraints
