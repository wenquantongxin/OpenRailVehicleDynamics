#include "orvd/vehicle_simulation/simulation_failure_archive.h"

#include <cstdio>
#include <stdexcept>
#include <string_view>
#include <utility>

#include <nlohmann/json.hpp>

#include "integration_statistics_json.h"
#include "simulation_failure_json.h"

namespace orvd::vehicle_simulation {

namespace {

std::string_view NumericalReason(
    integrators::ContinuousStateNumericalFailure::Reason reason) {
    using Reason = integrators::ContinuousStateNumericalFailure::Reason;
    switch (reason) {
        case Reason::kAdvanceWorkBudgetExhausted: return "advance_work_budget_exhausted";
        case Reason::kRequestedAccuracyUnattainable: return "requested_accuracy_unattainable";
        case Reason::kRepeatedErrorTestFailure: return "repeated_error_test_failure";
        case Reason::kRepeatedNonlinearConvergenceFailure: return "repeated_nonlinear_convergence_failure";
        case Reason::kNonFiniteRightHandSide: return "non_finite_right_hand_side";
        case Reason::kStepSizeUnderflow: return "step_size_underflow";
        case Reason::kRepeatedSingularLinearSystem: return "repeated_singular_linear_system";
        case Reason::kNonFiniteLinearSystem: return "non_finite_linear_system";
        case Reason::kNonFiniteState: return "non_finite_state";
        case Reason::kNonlinearConvergenceFailure: return "nonlinear_convergence_failure";
        case Reason::kSingularLinearSystem: return "singular_linear_system";
    }
    throw std::logic_error("integration accounting: unknown numerical failure reason");
}

nlohmann::json NonNumericalFailure(std::string_view type, const char* message) {
    return {{"exception_type", type}, {"reason", nullptr},
            {"backend_code", nullptr}, {"message", message}};
}

}  // namespace

nlohmann::json IntegrationFailureToJson(std::exception_ptr failure) {
    if (!failure) throw std::invalid_argument("integration accounting: failure is empty");
    try {
        std::rethrow_exception(failure);
    } catch (const integrators::ContinuousStateNumericalFailure& error) {
        return {{"exception_type", "continuous_state_numerical_failure"},
                {"reason", NumericalReason(error.reason())},
                {"backend_code", error.backend_code()}, {"message", error.what()}};
    } catch (const std::invalid_argument& error) {
        return NonNumericalFailure("invalid_argument", error.what());
    } catch (const std::logic_error& error) {
        return NonNumericalFailure("logic_error", error.what());
    } catch (const std::runtime_error& error) {
        return NonNumericalFailure("runtime_error", error.what());
    } catch (const std::exception& error) {
        return NonNumericalFailure("std_exception", error.what());
    } catch (...) {
        return NonNumericalFailure("non_standard_exception", "non-standard exception");
    }
}

std::optional<std::filesystem::path> RecordIntegrationFailure(
    const std::filesystem::path& output_directory, const IntegrationFailure& failure,
    const std::function<nlohmann::json()>& configuration) {
    nlohmann::json result{
        {"completed", false}, {"failure_stage", failure.phase},
        {"requested_terminal_time_seconds", failure.requested_terminal_time_seconds},
        {"requested_stop_time_seconds", failure.requested_stop_time_seconds},
        {"last_public_accepted_time_seconds", failure.last_accepted_time_seconds},
        {"work", IntegrationWorkToJson(failure.work)},
        {"numerical_timings", IntegrationTimingsToJson(failure.timings)},
        {"numerical_failure_reason", nullptr}, {"backend_code", nullptr}};
    const auto failure_details = IntegrationFailureToJson(failure.cause);
    result["failure"] = failure_details;
    result["original_message"] = failure_details.at("message");
    result["numerical_failure_reason"] = failure_details.at("reason");
    result["backend_code"] = failure_details.at("backend_code");
    const auto publication_error = TryPublishFailureResult(output_directory, [&] {
        result["configuration"] = configuration();
        return std::move(result);
    });
    if (publication_error) {
        std::fprintf(stderr, "could not publish failure result: %s\n", publication_error->c_str());
        return std::nullopt;
    }
    return FailureResultPath(output_directory);
}

void SimulationFailureArchive::operator()(const IntegrationFailure& failure) const {
    RecordIntegrationFailure(output_directory, failure,
                             [&] { return nlohmann::json::parse(serialize_configuration()); });
}

}  // namespace orvd::vehicle_simulation
