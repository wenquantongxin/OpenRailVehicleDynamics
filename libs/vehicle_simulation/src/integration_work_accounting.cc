#include "orvd/vehicle_simulation/vehicle_integration.h"

#include <algorithm>
#include <array>

namespace orvd::vehicle_simulation {

namespace {

using Statistics = IntegrationWorkLedger::Statistics;
using CounterMember = std::uint64_t Statistics::*;
constexpr std::array<CounterMember, 9> kCounters{
    &Statistics::successful_internal_step_count,
    &Statistics::right_hand_side_evaluation_count,
    &Statistics::linear_solver_right_hand_side_evaluation_count,
    &Statistics::error_test_failure_count,
    &Statistics::nonlinear_solver_iteration_count,
    &Statistics::nonlinear_solver_convergence_failure_count,
    &Statistics::linear_solver_setup_count,
    &Statistics::jacobian_evaluation_count,
    &Statistics::previous_tick_jacobian_reuse_count};

}  // namespace

void IntegrationWorkLedger::BeginEpoch(const Statistics& current) {
    ++epoch_count_;
    accounted_ = {};
    Capture(current);
}

void IntegrationWorkLedger::Capture(const Statistics& current) {
    for (const CounterMember field : kCounters) {
        total_.*field += current.*field - accounted_.*field;
    }
    total_.requested_dense_finite_difference_jacobian_worker_count =
        current.requested_dense_finite_difference_jacobian_worker_count;
    total_.peak_jacobian_worker_count =
        std::max(total_.peak_jacobian_worker_count, current.peak_jacobian_worker_count);
    total_.peak_contact_worker_count = std::max(
        total_.peak_contact_worker_count, current.peak_contact_worker_count);
    accounted_ = current;
}

std::uint64_t IntegrationWorkLedger::total_right_hand_side_evaluation_count() const {
    return total_.right_hand_side_evaluation_count + total_.linear_solver_right_hand_side_evaluation_count;
}

}  // namespace orvd::vehicle_simulation
