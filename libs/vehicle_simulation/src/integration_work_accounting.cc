#include "orvd/vehicle_simulation/vehicle_integration.h"

#include <array>
#include <limits>
#include <stdexcept>
#include <utility>

namespace orvd::vehicle_simulation {

namespace {

using Statistics = IntegrationWorkLedger::Statistics;
using CounterMember = std::uint64_t Statistics::*;
constexpr std::array<CounterMember, 8> kCounters{
    &Statistics::successful_internal_step_count,
    &Statistics::right_hand_side_evaluation_count,
    &Statistics::linear_solver_right_hand_side_evaluation_count,
    &Statistics::error_test_failure_count,
    &Statistics::nonlinear_solver_iteration_count,
    &Statistics::nonlinear_solver_convergence_failure_count,
    &Statistics::linear_solver_setup_count,
    &Statistics::jacobian_evaluation_count};
std::uint64_t CheckedAdd(std::uint64_t total, std::uint64_t addition) {
    if (addition > std::numeric_limits<std::uint64_t>::max() - total) {
        throw std::overflow_error("integration accounting: counter overflow");
    }
    return total + addition;
}

std::uint64_t CounterDelta(std::uint64_t current, std::uint64_t accounted) {
    if (current < accounted) {
        throw std::logic_error(
            "integration accounting: counter decreased inside an epoch");
    }
    return current - accounted;
}

std::uint64_t TotalRightHandSideEvaluations(const Statistics& statistics) {
    return CheckedAdd(statistics.right_hand_side_evaluation_count,
                      statistics.linear_solver_right_hand_side_evaluation_count);
}

}  // namespace

void IntegrationWorkLedger::BeginEpoch(
    const Statistics& current) {
    Account(current, true);
}

void IntegrationWorkLedger::Capture(
    const Statistics& current) {
    Account(current, false);
}

void IntegrationWorkLedger::Account(
    const Statistics& current, bool begin_epoch) {
    if (!begin_epoch && !available_) {
        throw std::logic_error("integration accounting: no statistics epoch has begun");
    }
    const int workers = current.requested_dense_finite_difference_jacobian_worker_count;
    if (workers < 0) {
        throw std::invalid_argument("integration accounting: negative worker identity");
    }
    if (worker_identity_.has_value() && *worker_identity_ != workers) {
        throw std::logic_error("integration accounting: Jacobian worker identity changed");
    }
    // Validate the complete update in local storage before changing the ledger.
    Statistics next_total = total_;
    const Statistics baseline = begin_epoch ? Statistics{} : accounted_;
    for (const CounterMember field : kCounters) {
        next_total.*field = CheckedAdd(next_total.*field,
                                     CounterDelta(current.*field, baseline.*field));
    }
    static_cast<void>(TotalRightHandSideEvaluations(next_total));
    next_total.requested_dense_finite_difference_jacobian_worker_count = workers;
    const std::uint64_t next_epoch_count =
        begin_epoch ? CheckedAdd(epoch_count_, 1) : epoch_count_;
    total_ = next_total;
    accounted_ = current;
    worker_identity_ = workers;
    epoch_count_ = next_epoch_count;
    available_ = true;
}

void IntegrationWorkLedger::MarkStatisticsUnavailable(std::string detail) {
    complete_ = false;
    errors_.push_back(std::move(detail));
}

std::uint64_t IntegrationWorkLedger::total_right_hand_side_evaluation_count() const {
    return TotalRightHandSideEvaluations(total_);
}

}  // namespace orvd::vehicle_simulation
