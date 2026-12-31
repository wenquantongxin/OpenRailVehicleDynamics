#pragma once

// Source-private evaluation of a batch of trial points at a common time.

#include <cstdint>
#include <exception>
#include <span>
#include <vector>

#include <Eigen/Core>

#include "jacobian_evaluation.h"
#include "orvd/integrators/continuous_state_advancer.h"

namespace orvd::integrators::internal {

struct DerivativeBatchResult final {
    std::int64_t attempted_right_hand_side_evaluation_count{};
    // A separate baseline, when needed, counts once. If it fails no points are tried.
    std::exception_ptr baseline_failure{};
    const Eigen::VectorXd* baseline_derivatives{nullptr};

    // One entry per point tried, in column order. Null means success. The serial
    // evaluator stops at the first failure; the parallel evaluator finishes the
    // batch. Points beyond this span were not tried. Both the span and any
    // baseline derivatives belong to the evaluator until its next call.
    std::span<const std::exception_ptr> failures{};
};

class DerivativeBatch {
   public:
    virtual ~DerivativeBatch() = default;

    [[nodiscard]] virtual int point_size() const noexcept = 0;
    [[nodiscard]] virtual int requested_worker_count() const noexcept = 0;

    // One point and one response per column in caller-owned matrices.
    // A batch has at least one column and at most point_size() columns.
    // baseline_state is used only for a separate baseline and may be empty otherwise.
    [[nodiscard]] virtual DerivativeBatchResult Evaluate(
        double time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& baseline_state,
        const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
        Eigen::Ref<Eigen::MatrixXd> derivatives) = 0;
};

class SerialDerivativeBatch final : public DerivativeBatch {
   public:
    SerialDerivativeBatch(ContinuousStateRhs& rhs, Eigen::Index point_size)
        : rhs_(rhs), failures_(static_cast<std::size_t>(point_size)) {}

    [[nodiscard]] int point_size() const noexcept override {
        return static_cast<int>(failures_.size());
    }

    [[nodiscard]] int requested_worker_count() const noexcept override { return 1; }

    [[nodiscard]] DerivativeBatchResult Evaluate(
        double time_seconds, const Eigen::Ref<const Eigen::VectorXd>&,
        const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
        Eigen::Ref<Eigen::MatrixXd> derivatives) override {
        DerivativeBatchResult result;
        const JacobianEvaluation evaluation;
        for (Eigen::Index column = 0; column < trial_states.cols(); ++column) {
            auto& failure = failures_[static_cast<std::size_t>(column)];
            ++result.attempted_right_hand_side_evaluation_count;
            try {
                rhs_.CalcTimeDerivatives(time_seconds, trial_states.col(column),
                                         derivatives.col(column));
                failure = nullptr;
            } catch (...) {
                failure = std::current_exception();
                break;
            }
        }
        result.failures = std::span(failures_).first(
            static_cast<std::size_t>(result.attempted_right_hand_side_evaluation_count));
        return result;
    }

   private:
    ContinuousStateRhs& rhs_;
    std::vector<std::exception_ptr> failures_;
};

}  // namespace orvd::integrators::internal
