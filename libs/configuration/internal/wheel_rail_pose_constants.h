#pragma once

#include "orvd/wheel_rail_contact/rail_gauge_datum.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"

namespace orvd::configuration {
struct VehicleWheelContactConfiguration;
namespace internal {

// The nominal constants, with the rail profile datum at the height of the track.
[[nodiscard]] wheel_rail_contact::WheelRailPoseConstants MakePoseConstants(
    const wheel_rail_contact::RailGaugeDatum& rail, wheel_rail_contact::WheelSide side,
    const VehicleWheelContactConfiguration& wheel);

}  // namespace internal
}  // namespace orvd::configuration
