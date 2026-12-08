#pragma once

#include <string>

#include "orvd/tyre_road_contact/fe253.h"

namespace orvd::forces {

// The wheel body origin is its centre. Friction coefficients belong to the
// horizontal road at this contact and can differ along and across the tyre.
struct TyreRoadContactDefinition {
    std::string name;
    std::string wheel_body_name;
    tyre_road_contact::Fe253Parameters parameters;
    double longitudinal_friction;
    double lateral_friction;
};

}  // namespace orvd::forces
