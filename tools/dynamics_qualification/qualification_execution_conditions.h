#pragma once

#include <nlohmann/json_fwd.hpp>

namespace orvd::forces {
class WheelRailContactForcePlan;
}  // namespace orvd::forces

namespace orvd::dynamics_qualification {

// A single startup snapshot of requested execution resources. It neither
// starts an OpenMP team nor changes thread placement or numerical behavior.
[[nodiscard]] nlohmann::json CaptureExecutionConditions(
    const forces::WheelRailContactForcePlan& contact_plan);

}  // namespace orvd::dynamics_qualification
