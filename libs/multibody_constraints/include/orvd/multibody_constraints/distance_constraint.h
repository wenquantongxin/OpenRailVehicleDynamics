#pragma once

#include <string>

#include "orvd/multibody_model/multibody_model_handles.h"

namespace orvd::multibody_constraints {

// Hold the two frame origins a positive distance apart. The multiplier is the force of the
// first body on the second along the line from the first origin to the second, in newtons.
// Positive means compression, negative tension. A coincident pair has no such direction.
struct DistanceConstraint {
    std::string name;
    multibody_model::FrameHandle first_frame;
    multibody_model::FrameHandle second_frame;
    double distance_meters{};
    bool may_be_redundant{};
};

}  // namespace orvd::multibody_constraints
