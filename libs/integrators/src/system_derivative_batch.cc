#include "system_derivative_batch.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

#include <omp.h>

#ifndef _OPENMP
#error "OpenMP compile semantics are required: _OPENMP is not defined"
#endif

#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::integrators::internal {
namespace {

using Clock = std::chrono::steady_clock;

[[nodiscard]] double SecondsSince(Clock::time_point begin) {
    return std::chrono::duration<double>(Clock::now() - begin).count();
}

}  // namespace

struct SystemDerivativeBatch::Worker final {
    Worker(const system_assembly::SystemInstance& system,
           const system_assembly::CompiledSystemPlan& plan,
           std::unique_ptr<system_assembly::SystemRuntimeContext> trial,
           NoCallTimeAppliedForces forces)
        : context(std::move(trial)), rhs(system, plan, *context, forces) {}

    // Declare context before rhs because the bridge borrows it.
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
    SystemRhsBridge rhs;
    double timed_seconds{0.0};
};

SystemDerivativeBatch::SystemDerivativeBatch(
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    const system_assembly::SystemRuntimeContext& source_context,
    std::vector<std::unique_ptr<system_assembly::SystemRuntimeContext>> contexts,
    std::unique_ptr<system_assembly::SystemRuntimeContext> baseline,
    NoCallTimeAppliedForces no_call_time_applied_forces)
    : system_(&system),
      plan_(&plan),
      source_context_(&source_context),
      state_size_(system.continuous_state_size()),
      failures_(static_cast<std::size_t>(state_size_)),
      attempted_(static_cast<std::size_t>(state_size_)) {
    Eigen::VectorXd initial_state(state_size_);
    system_->CopyContinuousState(*source_context_, initial_state);
    const auto make_worker = [&](auto& context) {
        plan_->SetStateWithHistory(*context, source_context_->time_seconds(),
                                   initial_state, *source_context_);
        auto worker = std::make_unique<Worker>(system, plan, std::move(context),
                                                no_call_time_applied_forces);
        worker->rhs.SynchronizeContextLocalDataFrom(source_context);
        return worker;
    };
    workers_.reserve(contexts.size());
    for (auto& context : contexts) workers_.push_back(make_worker(context));
    if (baseline) {
        baseline_ = make_worker(baseline);
        baseline_derivatives_.resize(state_size_);
    }
}

SystemDerivativeBatch::~SystemDerivativeBatch() = default;

DerivativeBatchResult SystemDerivativeBatch::Evaluate(
    double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& baseline_state,
    const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
    Eigen::Ref<Eigen::MatrixXd> derivatives) {
    if (baseline_state.size() != state_size_ || trial_states.rows() != state_size_ ||
        trial_states.cols() == 0 || trial_states.cols() > state_size_ ||
        derivatives.rows() != state_size_ || derivatives.cols() != trial_states.cols()) {
        throw std::invalid_argument("system derivative batch: incompatible matrix dimensions");
    }

    const bool timed = source_context_->wheel_rail_contact_is_timed();
    DerivativeBatchResult result;
    const auto* unperturbed = source_context_;
    const auto place_at_unperturbed_state = [&](Worker& worker) {
        plan_->SetStateWithHistory(*worker.context, time_seconds, baseline_state,
                                   *source_context_);
        system_->TimeWheelRailContact(*worker.context, timed);
    };
    if (baseline_) {
        Worker& baseline = *baseline_;
        place_at_unperturbed_state(baseline);
        const auto baseline_begin = timed ? Clock::now() : Clock::time_point{};
        result.attempted_right_hand_side_evaluation_count = 1;
        try {
            baseline.rhs.CalcTimeDerivatives(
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
        place_at_unperturbed_state(*workers_[static_cast<std::size_t>(index)]);
    }
    std::fill_n(failures_.begin(), point_count, nullptr);
    std::fill_n(attempted_.begin(), point_count, 0U);

#pragma omp parallel num_threads(worker_count)
    {
        if (omp_get_thread_num() == 0)
            peak_worker_count_ = std::max(peak_worker_count_, omp_get_num_threads());
        Worker& worker = *workers_[static_cast<std::size_t>(omp_get_thread_num())];
#pragma omp for schedule(dynamic, 1)
        for (int column = 0; column < point_count; ++column) {
            const auto column_begin = timed ? Clock::now() : Clock::time_point{};
            const auto index = static_cast<std::size_t>(column);
            try {
                plan_->SeedEvaluationCachesFrom(*unperturbed, *worker.context);
                attempted_[index] = 1U;
                worker.rhs.CalcTimeDerivatives(time_seconds, trial_states.col(column),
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
        total.columns_worker_seconds += worker->timed_seconds;
        total.wheel_rail_contact_worker_seconds +=
            worker->context->timed_wheel_rail_contact_seconds();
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
        worker->rhs.SynchronizeContextLocalDataFrom(source_context);
    }
    if (baseline_) {
        baseline_->rhs.SynchronizeContextLocalDataFrom(source_context);
    }
}

}  // namespace orvd::integrators::internal
