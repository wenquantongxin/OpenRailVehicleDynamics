#pragma once

#include <string>

#include <Eigen/Core>

namespace orvd::configuration {
class AssembledVehicleSystem;
}  // namespace orvd::configuration

namespace orvd::vehicle_simulation {

class VehicleIntegration;
class IntegrationWorkLedger;
struct IntegrationTimings;

// JSON fields for the performance report: numerical timings and accumulated integration work.
[[nodiscard]] std::string SerializeIntegrationPerformance(
    const IntegrationWorkLedger& work, const IntegrationTimings& timings);

// Includes the settings in effect at the end of the run.
[[nodiscard]] std::string SerializeIntegrationPerformance(const VehicleIntegration& integration);

// Method-independent physical [q; v; z] ownership from the assembled system.
// The model describes mechanical coordinates and the force plan names internal states.
// Geometry tags describe stored coordinates; scale_multiplier records only
// quaternion storage norm and is not a trajectory-comparison error budget.
[[nodiscard]] std::string SerializeContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state);

}  // namespace orvd::vehicle_simulation
