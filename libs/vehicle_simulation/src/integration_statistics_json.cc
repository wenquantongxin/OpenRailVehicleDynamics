#include "integration_statistics_json.h"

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
        {"peak_jacobian_worker_count", value.peak_jacobian_worker_count},
        {"peak_wheel_rail_contact_worker_count", value.peak_contact_worker_count},
        {"requested_dense_finite_difference_jacobian_worker_count", value.requested_dense_finite_difference_jacobian_worker_count}};
}

nlohmann::json IntegrationWorkToJson(const IntegrationWorkLedger& work) {
    nlohmann::json result{
        {"availability", "unavailable"},
        {"epoch_count", work.epoch_count()},
        {"integration_statistics", nullptr},
        {"total_right_hand_side_evaluation_count", nullptr}};
    if (work.integration_required() && work.epoch_count() == 0) return result;
    result["availability"] = work.integration_required() ? "complete" : "not_required";
    result["integration_statistics"] = IntegrationStatisticsToJson(work.total_statistics());
    result["total_right_hand_side_evaluation_count"] = work.total_right_hand_side_evaluation_count();
    return result;
}

nlohmann::json IntegrationTimingsToJson(const IntegrationTimings& timings) {
    nlohmann::json result{
        {"backend_construction_wall_seconds", timings.backend_construction_wall_seconds},
        {"advance_wall_seconds", timings.advance_wall_seconds},
        {"synchronization_wall_seconds", timings.synchronization_wall_seconds},
        {"total_wall_seconds", timings.total_wall_seconds()}};
    if (const auto& contact = timings.wheel_rail_contact) {
        result["trial_context_wheel_rail_contact_wall_seconds"] =
            contact->trial_context_wheel_rail_contact_wall_seconds;
        if (const auto& jacobian = contact->parallel_jacobian) {
            result["parallel_jacobian_columns_wall_seconds"] = jacobian->columns_wall_seconds;
            result["parallel_jacobian_columns_worker_seconds"] = jacobian->columns_worker_seconds;
            result["parallel_jacobian_wheel_rail_contact_worker_seconds"] =
                jacobian->wheel_rail_contact_worker_seconds;
            if (const auto& baseline = jacobian->baseline) {
                result["parallel_jacobian_baseline_wall_seconds"] = baseline->wall_seconds;
                result["parallel_jacobian_baseline_wheel_rail_contact_wall_seconds"] =
                    baseline->wheel_rail_contact_wall_seconds;
            }
        }
    }
    return result;
}

std::string SerializeIntegrationPerformance(
    const IntegrationWorkLedger& work, const IntegrationTimings& timings) {
    return nlohmann::json{{"numerical_timings", IntegrationTimingsToJson(timings)},
                          {"integration_work", IntegrationWorkToJson(work)}}.dump();
}

}  // namespace orvd::vehicle_simulation
