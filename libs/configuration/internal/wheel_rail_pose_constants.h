#pragma once

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

namespace orvd::configuration {
struct VehicleWheelContactConfiguration;
namespace internal {

[[nodiscard]] wheel_rail_contact::WheelRailPoseConstants MakePoseConstants(
    const wheel_rail_contact::RailGaugeDatum& rail, wheel_rail_contact::WheelSide side,
    double vertical_datum, const VehicleWheelContactConfiguration& wheel);

}  // namespace internal
}  // namespace orvd::configuration
