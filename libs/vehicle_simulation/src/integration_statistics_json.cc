#include "integration_statistics_json.h"

#include <cmath>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "orvd/vehicle_simulation/simulation_result_metadata.h"

namespace orvd::vehicle_simulation {

nlohmann::json IntegrationStatisticsToJson(const integrators::ContinuousStateIntegrationStatistics& value) {
    return {
        {"successful_internal_step_count", value.successful_internal_step_count},
        {"right_hand_side_evaluation_count", value.right_hand_side_evaluation_count},
        {"linear_solver_right_hand_side_evaluation_count", value.linear_solver_right_hand_side_evaluation_count},
        {"error_test_failure_count", value.error_test_failure_count},
        {"nonlinear_solver_iteration_count", value.nonlinear_solver_iteration_count},
        {"nonlinear_solver_convergence_failure_count", value.nonlinear_solver_convergence_failure_count},
        {"linear_solver_setup_count", value.linear_solver_setup_count},
        {"jacobian_evaluation_count", value.jacobian_evaluation_count},
        {"requested_dense_finite_difference_jacobian_worker_count", value.requested_dense_finite_difference_jacobian_worker_count}};
}

nlohmann::json IntegrationWorkToJson(const IntegrationWorkLedger& work) {
    nlohmann::json result{
        {"availability", !work.statistics_available() ? "unavailable" : (work.statistics_complete() ? "complete" : "partial")},
        {"epoch_count", work.epoch_count()},
        {"integration_statistics", nullptr},
        {"total_right_hand_side_evaluation_count", nullptr},
        {"statistics_errors", work.statistics_errors()}};
    if (work.statistics_available()) {
        result["integration_statistics"] = IntegrationStatisticsToJson(work.total_statistics());
        result["total_right_hand_side_evaluation_count"] = work.total_right_hand_side_evaluation_count();
    }
    return result;
}

nlohmann::json IntegrationTimingsToJson(const IntegrationTimings& timings) {
    for (const double value : {timings.backend_construction_wall_seconds, timings.advance_wall_seconds,
                               timings.synchronization_wall_seconds, timings.total_wall_seconds()}) {
        if (!std::isfinite(value) || value < 0.0) {
            throw std::invalid_argument("integration accounting: invalid elapsed time");
        }
    }
    return {{"backend_construction_wall_seconds", timings.backend_construction_wall_seconds},
            {"advance_wall_seconds", timings.advance_wall_seconds},
            {"synchronization_wall_seconds", timings.synchronization_wall_seconds},
            {"total_wall_seconds", timings.total_wall_seconds()}};
}

std::string SerializeIntegrationPerformance(
    const IntegrationWorkLedger& work, const IntegrationTimings& timings) {
    return nlohmann::json{{"numerical_timings", IntegrationTimingsToJson(timings)},
                          {"integration_work", IntegrationWorkToJson(work)}}.dump();
}

}  // namespace orvd::vehicle_simulation
