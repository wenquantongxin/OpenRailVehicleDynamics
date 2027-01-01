#include "orvd/vehicle_simulation/simulation_failure_archive.h"

#include "integration_statistics_json.h"
#include "integration_timing.h"
#include "simulation_failure_json.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <system_error>

#include <nlohmann/json.hpp>

#include "zhai_core.h"

namespace {

using namespace orvd::vehicle_simulation;
using Statistics = orvd::integrators::ContinuousStateIntegrationStatistics;
using NumericalFailure = orvd::integrators::ContinuousStateNumericalFailure;

void Require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

template <typename Exception = std::exception, typename Operation>
void Throws(Operation&& operation, const char* message) {
    bool caught = false;
    try { operation(); } catch (const Exception&) { caught = true; }
    Require(caught, message);
}

Statistics Counted(std::uint64_t value, int workers = 0) {
    return {value, value, value, value, value, value, value, value, workers};
}

void CheckLedgerDeltasAndIdentity() {
    IntegrationWorkLedger ledger;
    const auto unavailable = IntegrationWorkToJson(ledger);
    Require(unavailable.at("availability") == "unavailable" &&
                unavailable.at("integration_statistics").is_null() &&
                unavailable.at("total_right_hand_side_evaluation_count").is_null(),
            "no snapshot is unavailable, not a fabricated zero-work run");

    Statistics initial{};
    initial.right_hand_side_evaluation_count = 1;
    ledger.BeginEpoch(initial);
    Require(ledger.total_statistics().right_hand_side_evaluation_count == 1 &&
                ledger.total_statistics().requested_dense_finite_difference_jacobian_worker_count == 0 &&
                ledger.epoch_count() == 1,
            "mechanical initialization is counted and worker zero is a real identity");
    auto current = Counted(5);
    current.previous_tick_jacobian_reuse_count = 1;
    ledger.Capture(current);
    const auto captured = IntegrationWorkToJson(ledger);
    ledger.Capture(current);
    Require(IntegrationWorkToJson(ledger) == captured, "repeated snapshots add no work");
    current = Counted(8);
    current.previous_tick_jacobian_reuse_count = 1;
    current.peak_jacobian_worker_count = 3;
    current.peak_contact_worker_count = 2;
    ledger.Capture(current);
    Require(IntegrationStatisticsToJson(ledger.total_statistics()) ==
                IntegrationStatisticsToJson(current),
            "all counters use within-epoch differences across public calls");

    ledger.BeginEpoch(initial);
    Require(ledger.epoch_count() == 2 &&
                ledger.total_statistics().right_hand_side_evaluation_count == 9 &&
                ledger.total_statistics().linear_solver_right_hand_side_evaluation_count == 8,
            "successful reset immediately includes the new epoch's initial RHS once");
    auto next = initial;
    next.right_hand_side_evaluation_count = 4;
    next.successful_internal_step_count = 3;
    next.jacobian_evaluation_count = 1;
    next.previous_tick_jacobian_reuse_count = 1;
    next.peak_jacobian_worker_count = 1;
    next.peak_contact_worker_count = 3;
    ledger.Capture(next);
    Require(ledger.total_statistics().previous_tick_jacobian_reuse_count == 2,
            "a borrowed Jacobian is counted once per epoch, even across repeated snapshots");
    const auto work = IntegrationWorkToJson(ledger).at("integration_statistics");
    Require(work.at("peak_jacobian_worker_count") == 3 &&
                work.at("peak_wheel_rail_contact_worker_count") == 3,
            "each team size is the largest observed across all epochs");
    Require(ledger.total_statistics().successful_internal_step_count == 11 &&
                ledger.total_statistics().right_hand_side_evaluation_count == 12 &&
                IntegrationWorkToJson(ledger).at("total_right_hand_side_evaluation_count") == 20,
            "a second epoch adds ordinary and Jacobian work without double counting");

    IntegrationWorkLedger ode;
    ode.BeginEpoch(Counted(0, 1));
    ode.Capture(Counted(4, 1));
    Require(!IntegrationWorkToJson(ode).contains("coordinate_diagnostics"),
            "the tool ledger exposes public work statistics only");
}

class SwitchableProblem final : public orvd::integrators::internal::CoordinateSecondOrderProblem {
   public:
    int coordinate_size() const override { return 1; }
    int internal_state_size() const override { return 0; }
    void Evaluate(double, const Eigen::Ref<const Eigen::VectorXd>&,
                  const Eigen::Ref<const Eigen::VectorXd>&,
                  const Eigen::Ref<const Eigen::VectorXd>&,
                  Eigen::Ref<Eigen::VectorXd> b, Eigen::Ref<Eigen::VectorXd>) override {
        if (fail) throw std::runtime_error("physical evaluation refused");
        b[0] = 1.0;
    }
    bool fail{};
};

void CheckActualCoreInitializationAndFailedReset() {
    using namespace orvd::integrators::internal;
    SwitchableProblem problem;
    const CoordinateState initial{0.0, Eigen::VectorXd::Zero(1),
                                  Eigen::VectorXd::Zero(1), Eigen::VectorXd(0)};
    ZhaiCore core(problem, orvd::integrators::ZhaiConfiguration{0.1}, initial);
    IntegrationWorkLedger ledger;
    ledger.BeginEpoch(core.integration_statistics());
    for (int step = 0; step < 10; ++step) core.AdvanceOneStep();
    ledger.Capture(core.integration_statistics());
    for (int step = 0; step < 5; ++step) core.AdvanceOneStep();
    ledger.Capture(core.integration_statistics());
    Require(ledger.total_statistics().right_hand_side_evaluation_count == 16 &&
                ledger.total_statistics().successful_internal_step_count == 15,
            "real Zhai initialization and two public accounting intervals are counted once");

    problem.fail = true;
    Throws<std::runtime_error>([&] { core.Reinitialize(initial); }, "real initialization RHS failure is exposed");
    ledger.Capture(core.integration_statistics());
    Require(ledger.epoch_count() == 1 &&
                ledger.total_statistics().right_hand_side_evaluation_count == 17 &&
                ledger.total_statistics().successful_internal_step_count == 15,
            "failed reinitialization appends its attempted RHS to the old epoch");

    problem.fail = false;
    core.Reinitialize(initial);
    ledger.BeginEpoch(core.integration_statistics());
    for (int step = 0; step < 3; ++step) core.AdvanceOneStep();
    ledger.Capture(core.integration_statistics());
    Require(ledger.epoch_count() == 2 &&
                ledger.total_statistics().right_hand_side_evaluation_count == 21,
            "successful recovery opens exactly one new epoch including initialization");
    problem.fail = true;
    Throws<std::runtime_error>([&] { core.AdvanceOneStep(); }, "real positive-step failure is exposed");
    ledger.Capture(core.integration_statistics());
    Require(ledger.total_statistics().right_hand_side_evaluation_count == 22 &&
                ledger.total_statistics().successful_internal_step_count == 18,
            "failed advance preserves the attempted RHS without a successful step");
}

void CheckExceptionSafeTiming() {
    IntegrationTimings times;
    try {
        ScopedIntegrationTimer timer(times.backend_construction_wall_seconds);
        const auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(50);
        while (std::chrono::steady_clock::now() < until) {}
        throw std::runtime_error("construction failed after work");
    } catch (const std::runtime_error&) {}
    Require(times.backend_construction_wall_seconds > 0.0 &&
                IntegrationTimingsToJson(times).at("total_wall_seconds") == times.backend_construction_wall_seconds,
            "exception unwinding closes the construction timer");
    times.advance_wall_seconds = 2.0;
    times.synchronization_wall_seconds = 3.0;
    Require(std::abs(times.total_wall_seconds() - (times.backend_construction_wall_seconds + 5.0)) < 1e-14,
            "numerical lifetime total contains construction, advance and synchronization");
}

// The record tells of the wheel-rail contact only what was measured: nothing where the
// integration was not asked, and the parallel Jacobian's columns only where the method has
// them. None of it enters the total.
void CheckContactTimingRecord() {
    IntegrationTimings times;
    times.advance_wall_seconds = 2.0;
    Require(IntegrationTimingsToJson(times).size() == 4, "an integration that was not asked records no contact time");
    times.wheel_rail_contact.emplace().trial_context_wheel_rail_contact_wall_seconds = 1.25;
    const auto trial = IntegrationTimingsToJson(times);
    Require(trial.size() == 5 && trial.at("trial_context_wheel_rail_contact_wall_seconds") == 1.25,
            "a method without the parallel Jacobian records the trial context's contact time alone");
    times.wheel_rail_contact->parallel_jacobian = {0.5, 3.0, 2.5};
    const auto full = IntegrationTimingsToJson(times);
    Require(full.size() == 8 && full.at("parallel_jacobian_columns_wall_seconds") == 0.5 &&
                full.at("parallel_jacobian_columns_worker_seconds") == 3.0 &&
                full.at("parallel_jacobian_wheel_rail_contact_worker_seconds") == 2.5 &&
                full.at("total_wall_seconds") == 2.0,
            "the columns of the parallel Jacobian are recorded beside it and outside the total");
    times.wheel_rail_contact->parallel_jacobian->baseline = {0.25, 0.125};
    const auto paired = IntegrationTimingsToJson(times);
    Require(paired.size() == 10 && paired.at("parallel_jacobian_baseline_wall_seconds") == 0.25 &&
                paired.at("parallel_jacobian_baseline_wheel_rail_contact_wall_seconds") == 0.125,
            "the baselines of a Jacobian that evaluates its own are recorded with its columns");
}

class TemporaryDirectory final {
   public:
    explicit TemporaryDirectory(const std::filesystem::path& fixture_directory) {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        std::filesystem::create_directories(fixture_directory);
        for (int ordinal = 0; ordinal < 100; ++ordinal) {
            const auto candidate = fixture_directory / (std::to_string(stamp) + "-" + std::to_string(ordinal));
            if (std::filesystem::create_directory(candidate)) { path = candidate; return; }
        }
        throw std::runtime_error("could not reserve accounting test directory");
    }
    ~TemporaryDirectory() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    std::filesystem::path path;
};

std::string ReadText(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    Require(input.is_open(), "test output file exists");
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void CheckFailureSidecarAndClassification(const std::filesystem::path& fixture_directory) {
    TemporaryDirectory temporary(fixture_directory);
    const auto output = temporary.path / "run";
    const auto success_partial = temporary.path / "run.partial";
    std::filesystem::create_directory(success_partial);
    { std::ofstream marker(success_partial / "owned-by-success-transaction"); marker << "retained"; }

    nlohmann::json failure;
    try {
        throw NumericalFailure(NumericalFailure::Reason::kAdvanceWorkBudgetExhausted,
                               0, "one public advance exhausted its step budget");
    } catch (...) {
        failure = IntegrationFailureToJson(std::current_exception());
    }
    Require(failure.at("reason") == "advance_work_budget_exhausted" &&
                failure.at("backend_code") == 0 &&
                failure.at("exception_type") == "continuous_state_numerical_failure",
            "public reason and original backend code have separate serialized identities");
    const nlohmann::json payload{{"phase", "advance"}, {"failure", failure},
                                 {"method_configuration", {{"method", "zhai"}, {"step_size_seconds", 0.01}}}};
    RequireFailureResultDestinationAvailable(output);
    PublishFailureResult(output, payload);
    const auto destination = FailureResultPath(output);
    const auto bytes = ReadText(destination);
    const auto parsed = nlohmann::json::parse(bytes);
    Require(destination.filename() == "run.failure_result.json" &&
                parsed.at("status") == "FAILED" && parsed.at("failure") == failure &&
                !std::filesystem::exists(output) &&
                !std::filesystem::exists(temporary.path / "run.failure_result.json.partial") &&
                ReadText(success_partial / "owned-by-success-transaction") == "retained",
            "sidecar publication is independent, complete and cleans only its own temporary storage");

    Throws<std::invalid_argument>([&] { RequireFailureResultDestinationAvailable(output); },
                                  "a rerun refuses the existing failure record");

    const auto successful = temporary.path / "successful";
    std::filesystem::create_directory(successful);
    Throws<std::invalid_argument>([&] { RequireFailureResultDestinationAvailable(successful); },
                                  "a rerun refuses the existing success directory");
    const auto busy = temporary.path / "busy";
    const auto busy_partial = temporary.path / "busy.failure_result.json.partial";
    std::filesystem::create_directory(busy_partial);
    { std::ofstream marker(busy_partial / "foreign"); marker << "untouched"; }
    Throws<std::invalid_argument>([&] { RequireFailureResultDestinationAvailable(busy); },
                                  "an existing failure staging directory is refused");
    Require(ReadText(busy_partial / "foreign") == "untouched", "foreign partial storage is not removed");

    try { throw std::runtime_error("physical model refused the trial"); }
    catch (...) {
        const auto value = IntegrationFailureToJson(std::current_exception());
        Require(value.at("exception_type") == "runtime_error" &&
                    value.at("reason").is_null() && value.at("backend_code").is_null() &&
                    value.at("message") == "physical model refused the trial",
                "physical exceptions retain their message without an invented numerical reason");
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        CheckLedgerDeltasAndIdentity();
        CheckActualCoreInitializationAndFailedReset();
        CheckExceptionSafeTiming();
        CheckContactTimingRecord();
        CheckFailureSidecarAndClassification(argv[1]);
        std::cout << "simulation run accounting verified\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "simulation run accounting failed: " << error.what() << '\n';
        return 1;
    }
}
