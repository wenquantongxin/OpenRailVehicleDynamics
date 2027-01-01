#include "system_derivative_batch.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

#include <omp.h>

#ifndef _OPENMP
#error "OpenMP compile semantics are required: _OPENMP is not defined"
#endif

#include "jacobian_evaluation.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::integrators::internal {
namespace {

using Clock = std::chrono::steady_clock;

[[nodiscard]] double SecondsSince(Clock::time_point begin) {
    return std::chrono::duration<double>(Clock::now() - begin).count();
}

}  // namespace

SystemDerivativeBatch::SystemDerivativeBatch(
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    const system_assembly::SystemRuntimeContext& source_context,
    std::vector<Worker> workers, std::optional<Worker> baseline)
    : system_(&system),
      plan_(&plan),
      source_context_(&source_context),
      state_size_(workers.front().rhs->continuous_state_size()),
      workers_(std::move(workers)),
      baseline_(std::move(baseline)),
      source_state_(system.continuous_state_size()),
      failures_(static_cast<std::size_t>(state_size_)),
      attempted_(static_cast<std::size_t>(state_size_)) {
    SynchronizeContextLocalDataFrom(source_context);
    if (baseline_) baseline_derivatives_.resize(state_size_);
}

DerivativeBatchResult SystemDerivativeBatch::Evaluate(
    double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& baseline_state,
    const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
    Eigen::Ref<Eigen::MatrixXd> derivatives) {
    if ((baseline_ && baseline_state.size() != state_size_) ||
        trial_states.rows() != state_size_ || trial_states.cols() == 0 ||
        trial_states.cols() > state_size_ ||
        derivatives.rows() != state_size_ || derivatives.cols() != trial_states.cols()) {
        throw std::invalid_argument("system derivative batch: incompatible matrix dimensions");
    }

    const bool timed = source_context_->wheel_rail_contact_is_timed();
    DerivativeBatchResult result;
    const auto* unperturbed = source_context_;
    // The trial points may use different coordinates. Copy the physical state
    // with its step history; each RHS then sets its own trial time and state.
    system_->CopyContinuousState(*source_context_, source_state_);
    const auto prepare = [&](Worker& worker) {
        plan_->SetStateWithHistory(*worker.context, source_context_->time_seconds(),
                                   source_state_, *source_context_);
        worker.context->CopyTrialIntervalFrom(*source_context_);
        system_->TimeWheelRailContact(*worker.context, timed);
    };
    if (baseline_) {
        Worker& baseline = *baseline_;
        prepare(baseline);
        const auto baseline_begin = timed ? Clock::now() : Clock::time_point{};
        result.attempted_right_hand_side_evaluation_count = 1;
        try {
            const JacobianEvaluation evaluation;
            baseline.rhs->CalcTimeDerivatives(
                time_seconds, baseline_state, baseline_derivatives_);
        } catch (...) {
            result.baseline_failure = std::current_exception();
        }
        if (timed) {
            baseline.timed_seconds += SecondsSince(baseline_begin);
        }
        if (result.baseline_failure != nullptr) {
            return result;
        }
        result.baseline_derivatives = &baseline_derivatives_;
        unperturbed = baseline.context.get();
    }

    const auto begin = timed ? Clock::now() : Clock::time_point{};
    const int point_count = static_cast<int>(trial_states.cols());
    const int worker_count = std::min(requested_worker_count(), point_count);
    for (int index = 0; index < worker_count; ++index) {
        prepare(workers_[static_cast<std::size_t>(index)]);
    }
    std::fill_n(failures_.begin(), point_count, nullptr);
    std::fill_n(attempted_.begin(), point_count, 0U);

#pragma omp parallel num_threads(worker_count)
    {
        if (omp_get_thread_num() == 0)
            peak_worker_count_ = std::max(peak_worker_count_, omp_get_num_threads());
        Worker& worker = workers_[static_cast<std::size_t>(omp_get_thread_num())];
        const JacobianEvaluation evaluation;
#pragma omp for schedule(dynamic, 1)
        for (int column = 0; column < point_count; ++column) {
            const auto column_begin = timed ? Clock::now() : Clock::time_point{};
            const auto index = static_cast<std::size_t>(column);
            try {
                plan_->SeedEvaluationCachesFrom(*unperturbed, *worker.context);
                attempted_[index] = 1U;
                worker.rhs->CalcTimeDerivatives(time_seconds, trial_states.col(column),
                                                derivatives.col(column));
            } catch (...) {
                failures_[index] = std::current_exception();
            }
            if (timed) {
                worker.timed_seconds += SecondsSince(column_begin);
            }
        }
    }

    result.failures = std::span(failures_).first(static_cast<std::size_t>(point_count));
    for (int column = 0; column < point_count; ++column) {
        result.attempted_right_hand_side_evaluation_count +=
            attempted_[static_cast<std::size_t>(column)];
    }
    if (timed) {
        timed_columns_wall_seconds_ += SecondsSince(begin);
    }
    return result;
}

void SystemDerivativeBatch::IncludeWorkerCounts(
    ContinuousStateIntegrationStatistics& work) const {
    work.peak_jacobian_worker_count = peak_worker_count_;
    // The baseline may split the work differently from a trial evaluation.
    if (baseline_)
        work.peak_contact_worker_count = std::max(
            work.peak_contact_worker_count, baseline_->context->peak_contact_worker_count());
}

// What its columns took while timed. Each worker adds up its own columns,
// and the workers are added up here. The baselines stand apart.
WheelRailContactTimings::ParallelJacobian SystemDerivativeBatch::timings() const {
    WheelRailContactTimings::ParallelJacobian total{
        .columns_wall_seconds = timed_columns_wall_seconds_};
    for (const auto& worker : workers_) {
        total.columns_worker_seconds += worker.timed_seconds;
        total.wheel_rail_contact_worker_seconds +=
            worker.context->timed_wheel_rail_contact_seconds();
    }
    if (baseline_) {
        total.baseline = {
            .wall_seconds = baseline_->timed_seconds,
            .wheel_rail_contact_wall_seconds =
                baseline_->context->timed_wheel_rail_contact_seconds()};
    }
    return total;
}

void SystemDerivativeBatch::SynchronizeContextLocalDataFrom(
    const system_assembly::SystemRuntimeContext& source_context) {
    for (const auto& worker : workers_) {
        system_->CopyContextLocalData(source_context, *worker.context);
    }
    if (baseline_) {
        system_->CopyContextLocalData(source_context, *baseline_->context);
    }
}

}  // namespace orvd::integrators::internal
