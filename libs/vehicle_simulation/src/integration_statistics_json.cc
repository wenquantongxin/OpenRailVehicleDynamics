#include "integration_statistics_json.h"

#include <nlohmann/json.hpp>

#include "orvd/configuration/integration_method_report.h"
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

namespace {
using Json = nlohmann::json;
namespace fields = configuration::integration_field_names;

Json Components(const Eigen::VectorXd& values) {
    return Json::array_t(values.begin(), values.end());
}

Json MethodSettings(const integrators::EffectiveBdfSettings& value) {
    Json result{
        {"maximum_bdf_order", value.maximum_bdf_order},
        {fields::kJacobianIncrementRule, configuration::JacobianIncrementRuleWord(value.jacobian_increment_rule)},
        {fields::kRelativeTolerance, value.relative_tolerance},
        {"component_absolute_tolerances", Components(value.component_absolute_tolerances)},
        {"linear_setup_frequency", value.linear_setup_frequency},
        {"jacobian_evaluation_frequency", value.jacobian_evaluation_frequency},
        {"maximum_steps_per_cvode_call", value.maximum_steps_per_cvode_call},
        {"stability_limit_detection", value.stability_limit_detection},
        {"projection_enabled", value.projection.has_value()},
        {"sundials_version", nullptr}};
    if (value.sundials_version) result["sundials_version"] = *value.sundials_version;
    if (const auto& projection = value.projection) {
        result["project_error_estimate"] = projection->project_error_estimate;
        result["minimum_step_seconds"] = projection->minimum_step_seconds;
    }
    return result;
}

Json MethodSettings(const integrators::EffectiveRadau5Settings& value) {
    return {{fields::kRelativeTolerance, value.tolerances.relative_tolerance()},
            {"component_absolute_tolerances", Components(value.tolerances.component_absolute_tolerances())},
            {"corrects_step_ends", value.corrects_step_ends},
            {"derived", {{fields::kRelativeTolerance, value.derived.relative_tolerance},
                         {"component_absolute_tolerances", Components(value.derived.component_absolute_tolerances)},
                         {"newton_tolerance", value.derived.newton_tolerance}}}};
}

Json MethodSettings(const integrators::EffectiveNewmarkSettings& value) {
    const auto& solver = value.nonlinear_solver;
    return {{"nominal_step_size_seconds", value.nominal_step_size_seconds},
            {integrators::newton_fields::kMaximumIterations.name, solver.maximum_iterations},
            {"scales_at_last_initialization", {
                {"position_correction", Components(solver.position_correction_scales)},
                {"velocity_correction", Components(solver.velocity_correction_scales)},
                {"internal_state_correction", Components(solver.internal_state_correction_scales)},
                {"acceleration_residual", Components(solver.acceleration_residual_scales)},
                {"internal_state_residual", Components(solver.internal_state_residual_scales)},
                {"unknown_reference", Components(solver.unknown_reference_scales)}}}};
}

Json MethodSettings(const integrators::ZhaiConfiguration& value) {
    return {{"nominal_step_size_seconds", value.step_size_seconds}};
}
}  // namespace

nlohmann::json EffectiveSettingsToJson(const integrators::EffectiveIntegrationSettings& settings) {
    auto result = std::visit([](const auto& method) { return MethodSettings(method); }, settings.method);
    result["method"] = settings.method_identifier;
    result[fields::kAdvanceBudget] = settings.maximum_internal_steps_per_advance;
    return result;
}

nlohmann::json IntegrationPerformanceToJson(const VehicleIntegration& integration) {
    const auto settings = integration.effective_settings();
    return {{"numerical_timings", IntegrationTimingsToJson(integration.timings())},
            {"integration_work", IntegrationWorkToJson(integration.ledger())},
            {"effective_integration_settings", settings ? EffectiveSettingsToJson(*settings) : Json(nullptr)}};
}

std::string SerializeIntegrationPerformance(const VehicleIntegration& integration) {
    return IntegrationPerformanceToJson(integration).dump();
}

std::string SerializeIntegrationPerformance(
    const IntegrationWorkLedger& work, const IntegrationTimings& timings) {
    return nlohmann::json{{"numerical_timings", IntegrationTimingsToJson(timings)},
                          {"integration_work", IntegrationWorkToJson(work)}}.dump();
}

}  // namespace orvd::vehicle_simulation
