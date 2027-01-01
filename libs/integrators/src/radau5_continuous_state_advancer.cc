#include "radau5_continuous_state_advancer.h"

#include <cmath>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "derivative_batch.h"
#include "jacobian_evaluation.h"
#include "orvd/radau5/radau5_core.h"

namespace orvd::integrators {

void RequireValidRadau5Tolerances(const ContinuousStateErrorTolerances& tolerances) {
    std::optional<Eigen::Index> absolute_entry;
    try {
        const radau5::ToleranceTransformation transform(tolerances.relative_tolerance());
        const auto& absolute = tolerances.component_absolute_tolerances();
        for (Eigen::Index index = 0; index < absolute.size(); ++index) {
            absolute_entry = index;
            (void)transform.Absolute(absolute[index]);
        }
    } catch (const std::invalid_argument& error) {
        throw ToleranceParameterError(absolute_entry, error.what());
    }
}

namespace {

[[nodiscard]] std::optional<ContinuousStateNumericalFailure::Reason>
ClassifyRadau5AdvanceFailure(radau5::Failure::Reason reason) noexcept {
    using PublicReason = ContinuousStateNumericalFailure::Reason;
    switch (reason) {
        case radau5::Failure::Reason::kNonFiniteRhs:
            return PublicReason::kNonFiniteRightHandSide;
        case radau5::Failure::Reason::kTrialBudgetExceeded:
            return PublicReason::kAdvanceWorkBudgetExhausted;
        case radau5::Failure::Reason::kStepTooSmall:
            return PublicReason::kStepSizeUnderflow;
        case radau5::Failure::Reason::kRepeatedlySingular:
            return PublicReason::kRepeatedSingularLinearSystem;
        case radau5::Failure::Reason::kNonFiniteLinearSystem:
            return PublicReason::kNonFiniteLinearSystem;
        case radau5::Failure::Reason::kFatalRhs:
        case radau5::Failure::Reason::kRecoverableRhsExhausted:
        case radau5::Failure::Reason::kNonFiniteInternalState:
            return std::nullopt;
    }
    return std::nullopt;
}

}  // namespace

class Radau5ContinuousStateAdvancer::Implementation final {
   public:
    class Callback final : public radau5::RhsEvaluator,
                           public radau5::StepEndCorrector {
       public:
        Callback(ContinuousStateRhs& rhs, internal::DerivativeBatch* batch)
            : rhs_(&rhs), state_size_(rhs.continuous_state_size()), batch_(batch) {}

        [[nodiscard]] int requested_worker_count() const noexcept {
            return batch_ ? batch_->requested_worker_count() : 1;
        }

        [[nodiscard]] int continuous_state_size() const noexcept override {
            return state_size_;
        }

        [[nodiscard]] radau5::RhsEvaluationStatus Evaluate(
            double time_seconds,
            const Eigen::Ref<const Eigen::VectorXd>& state,
            Eigen::Ref<Eigen::VectorXd> derivatives) noexcept override {
            return EvaluateTrial([&] {
                rhs_->CalcTimeDerivatives(time_seconds, state, derivatives);
            });
        }

        [[nodiscard]] std::size_t EvaluateBatch(
            double time_seconds,
            const Eigen::Ref<const Eigen::VectorXd>& baseline_state,
            const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
            Eigen::Ref<Eigen::MatrixXd> derivatives,
            std::span<radau5::RhsEvaluationStatus> statuses) noexcept override {
            if (!batch_) {
                const internal::JacobianEvaluation evaluation;
                return RhsEvaluator::EvaluateBatch(
                    time_seconds, baseline_state, trial_states, derivatives, statuses);
            }
            try {
                const auto result = batch_->Evaluate(
                    time_seconds, baseline_state, trial_states, derivatives);
                recoverable_exception_ = nullptr;
                bool found_fatal = false;
                for (std::size_t index = 0; index < result.failures.size(); ++index) {
                    const auto& error = result.failures[index];
                    if (!error) {
                        statuses[index] = radau5::RhsEvaluationStatus::kSuccess;
                    } else if (rhs_->IsRecoverableFailure(error)) {
                        statuses[index] = radau5::RhsEvaluationStatus::kRecoverableFailure;
                        if (!recoverable_exception_) recoverable_exception_ = error;
                    } else {
                        statuses[index] = radau5::RhsEvaluationStatus::kFatalFailure;
                        if (!found_fatal) fatal_exception_ = error;
                        found_fatal = true;
                    }
                }
                return result.failures.size();
            } catch (...) {
                fatal_exception_ = std::current_exception();
                return 0;
            }
        }

        [[nodiscard]] radau5::RhsEvaluationStatus CalcStepEndCorrection(
            const Eigen::Ref<const Eigen::VectorXd>& step_start_state,
            double end_time_seconds,
            const Eigen::Ref<const Eigen::VectorXd>& candidate,
            Eigen::Ref<Eigen::VectorXd> correction) noexcept override {
            return EvaluateTrial([&] {
                rhs_->CalcStepEndCorrection(step_start_state, end_time_seconds,
                                            candidate, correction);
            });
        }

        [[nodiscard]] std::exception_ptr ExceptionFor(
            radau5::Failure::Reason reason) const noexcept {
            if (reason == radau5::Failure::Reason::kFatalRhs) return fatal_exception_;
            if (reason == radau5::Failure::Reason::kRecoverableRhsExhausted) {
                return recoverable_exception_;
            }
            return nullptr;
        }

        void ClearExceptions() noexcept {
            fatal_exception_ = nullptr;
            recoverable_exception_ = nullptr;
        }

       private:
        radau5::RhsEvaluationStatus EvaluateTrial(auto evaluate) noexcept {
            try {
                evaluate();
                recoverable_exception_ = nullptr;
                return radau5::RhsEvaluationStatus::kSuccess;
            } catch (...) {
                const auto error = std::current_exception();
                if (rhs_->IsRecoverableFailure(error)) {
                    recoverable_exception_ = error;
                    return radau5::RhsEvaluationStatus::kRecoverableFailure;
                }
                fatal_exception_ = error;
                return radau5::RhsEvaluationStatus::kFatalFailure;
            }
        }

        ContinuousStateRhs* rhs_;
        int state_size_;
        internal::DerivativeBatch* batch_;
        // Keep the first recoverable error of the current trial for exhausted retries.
        std::exception_ptr recoverable_exception_;
        // Retain the first fatal error across retries until an earlier column supersedes it.
        std::exception_ptr fatal_exception_;
    };

    Implementation(ContinuousStateRhs& rhs,
                   double initial_time_seconds,
                   Eigen::VectorXd initial_continuous_state,
                   ContinuousStateErrorTolerances tolerances,
                   internal::DerivativeBatch* batch)
        : callback_(rhs, batch),
          tolerances_(std::move(tolerances)),
          corrects_step_ends_(rhs.corrects_step_ends()),
          core_(callback_, initial_time_seconds,
                std::move(initial_continuous_state),
                tolerances_.relative_tolerance(),
                tolerances_.component_absolute_tolerances(),
                corrects_step_ends_ ? &callback_ : nullptr) {}

    [[nodiscard]] EffectiveRadau5Settings Settings() const {
        const radau5::ToleranceTransformation transform(tolerances_.relative_tolerance());
        auto absolute = tolerances_.component_absolute_tolerances();
        for (auto& value : absolute) value = transform.Absolute(value);
        return {tolerances_, corrects_step_ends_,
                {transform.relative(), std::move(absolute), transform.newton()}};
    }

    [[nodiscard]] int state_size() const noexcept {
        return core_.continuous_state_size();
    }

    [[nodiscard]] double time_seconds() const noexcept {
        return core_.current_time_seconds();
    }

    [[nodiscard]] ContinuousStateIntegrationStatistics Statistics()
        const noexcept {
        const radau5::Statistics value = core_.statistics();
        return ContinuousStateIntegrationStatistics{
            value.successful_internal_step_count,
            value.right_hand_side_evaluation_count,
            value.linear_solver_right_hand_side_evaluation_count,
            value.error_test_failure_count,
            value.nonlinear_solver_iteration_count,
            value.nonlinear_solver_convergence_failure_count,
            value.linear_solver_setup_count,
            value.jacobian_evaluation_count,
            callback_.requested_worker_count()};
    }

    void CopyCurrentState(Eigen::Ref<Eigen::VectorXd> output) const {
        core_.CopyCurrentState(output);
    }

    [[nodiscard]] ContinuousStateInternalStep Advance(
        double stop_time_seconds,
        Eigen::Ref<Eigen::VectorXd> endpoint_continuous_state) {
        if (!std::isfinite(stop_time_seconds)) {
            throw std::invalid_argument(
                "Radau5 continuous-state advancer: stop time must be finite");
        }
        if (stop_time_seconds < core_.current_time_seconds()) {
            throw std::invalid_argument(
                "Radau5 continuous-state advancer: stop time precedes the "
                "current successful endpoint");
        }
        if (endpoint_continuous_state.size() != core_.continuous_state_size()) {
            throw std::invalid_argument(
                "Radau5 continuous-state advancer: endpoint output has the "
                "wrong size; nothing was written");
        }

        radau5::InternalStep step;
        try {
            step = core_.AdvanceOneAcceptedStepToward(stop_time_seconds);
        } catch (const radau5::Failure& failure) {
            if (auto error = callback_.ExceptionFor(failure.reason())) {
                std::rethrow_exception(error);
            }
            const auto reason =
                ClassifyRadau5AdvanceFailure(failure.reason());
            if (!reason.has_value()) throw;
            throw ContinuousStateNumericalFailure(
                *reason, static_cast<int>(failure.reason()),
                std::string("Radau5 continuous-state advancer: ") +
                    failure.what());
        }
        core_.CopyCurrentState(endpoint_continuous_state);
        return ContinuousStateInternalStep{
            step.start_time_seconds, step.end_time_seconds,
            step.reached_stop};
    }

    void Reinitialize(
        double committed_time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& committed_continuous_state) {
        core_.Reinitialize(committed_time_seconds, committed_continuous_state);
        callback_.ClearExceptions();
    }

    void InvalidateLinearizationAfterNumericalRhsHistoryChange() noexcept {
        core_.InvalidateLinearizationAfterNumericalRhsHistoryChange();
    }

    [[nodiscard]] std::optional<ContinuousStateDenseOutputInterval>
    DenseInterval() const noexcept {
        const auto interval = core_.dense_output_interval();
        if (!interval.has_value()) return std::nullopt;
        return ContinuousStateDenseOutputInterval{
            interval->start_time_seconds, interval->end_time_seconds};
    }

    void CopyDenseState(double time_seconds,
                        Eigen::Ref<Eigen::VectorXd> output) const {
        core_.CopyDenseState(time_seconds, output);
    }

   private:
    // The callback must outlive the core that borrows it.
    Callback callback_;
    const ContinuousStateErrorTolerances tolerances_;
    const bool corrects_step_ends_;
    radau5::Core core_;
};

Radau5ContinuousStateAdvancer::Radau5ContinuousStateAdvancer(
    ContinuousStateRhs& rhs,
    double initial_time_seconds,
    Eigen::VectorXd initial_continuous_state,
    ContinuousStateErrorTolerances tolerances,
    internal::DerivativeBatch* batch)
    : implementation_(std::make_unique<Implementation>(
          rhs, initial_time_seconds, std::move(initial_continuous_state),
          std::move(tolerances), batch)) {}

Radau5ContinuousStateAdvancer::~Radau5ContinuousStateAdvancer() = default;

int Radau5ContinuousStateAdvancer::continuous_state_size() const {
    return implementation_->state_size();
}

double Radau5ContinuousStateAdvancer::current_time_seconds() const {
    return implementation_->time_seconds();
}

ContinuousStateIntegrationStatistics
Radau5ContinuousStateAdvancer::integration_statistics() const {
    return implementation_->Statistics();
}

EffectiveRadau5Settings Radau5ContinuousStateAdvancer::effective_settings() const {
    return implementation_->Settings();
}

void Radau5ContinuousStateAdvancer::CopyCurrentState(
    Eigen::Ref<Eigen::VectorXd> continuous_state) const {
    implementation_->CopyCurrentState(continuous_state);
}

ContinuousStateInternalStep
Radau5ContinuousStateAdvancer::AdvanceOneInternalStepToward(
    double stop_time_seconds,
    Eigen::Ref<Eigen::VectorXd> endpoint_continuous_state) {
    return implementation_->Advance(stop_time_seconds,
                                    endpoint_continuous_state);
}

void Radau5ContinuousStateAdvancer::ReinitializeAfterExternalChange(
    double committed_time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& committed_continuous_state) {
    implementation_->Reinitialize(committed_time_seconds,
                                  committed_continuous_state);
}

void Radau5ContinuousStateAdvancer::
    InvalidateLinearizationAfterNumericalRhsHistoryChange() noexcept {
    implementation_
        ->InvalidateLinearizationAfterNumericalRhsHistoryChange();
}

std::optional<ContinuousStateDenseOutputInterval>
Radau5ContinuousStateAdvancer::dense_output_interval() const {
    return implementation_->DenseInterval();
}

void Radau5ContinuousStateAdvancer::CopyDenseState(
    double time_seconds,
    Eigen::Ref<Eigen::VectorXd> continuous_state) const {
    implementation_->CopyDenseState(time_seconds, continuous_state);
}

}  // namespace orvd::integrators
