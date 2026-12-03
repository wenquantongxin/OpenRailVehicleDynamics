#pragma once

#include <string>

#include <Eigen/Core>

namespace orvd::configuration {
class AssembledVehicleSystem;
}  // namespace orvd::configuration

namespace orvd::vehicle_simulation {

class IntegrationWorkLedger;
struct IntegrationTimings;

// JSON fields for the performance report: numerical timings and accumulated integration work.
[[nodiscard]] std::string SerializeIntegrationPerformance(
    const IntegrationWorkLedger& work, const IntegrationTimings& timings);

// Method-independent physical [q; v; z] ownership. Every range comes from the
// assembled model and binding, not a vehicle-specific positional convention.
// Geometry tags describe stored coordinates; scale_multiplier records only
// quaternion storage norm and is not a trajectory-comparison error budget.
[[nodiscard]] std::string SerializeContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state);

}  // namespace orvd::vehicle_simulation
