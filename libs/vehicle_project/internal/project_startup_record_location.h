#pragma once

#include "record_validation_error.h"

namespace orvd::vehicle_project {
struct VehicleProject;

namespace internal {

// The source project record and field of a generated start-up value. Records
// already expressed in the project's terms keep their location.
[[nodiscard]] configuration::internal::RecordLocation ProjectSourceOfStartupField(
    const VehicleProject& project, const configuration::internal::RecordLocation& location);

}  // namespace internal
}  // namespace orvd::vehicle_project
