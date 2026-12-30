#include "continuous_state_advancer_contract.h"

#include <array>
#include <cstdio>
#include <exception>
#include <memory>
#include <span>
#include <utility>

#include <Eigen/Dense>

#include "derivative_batch.h"
#include "orvd/radau5/radau5_core.h"
#include "radau5_continuous_state_advancer.h"

namespace {

std::unique_ptr<orvd::integrators::ContinuousStateAdvancer>
MakeRadau5Advancer(
    orvd::integrators::ContinuousStateRhs& rhs,
    double initial_time_seconds,
    Eigen::VectorXd initial_continuous_state,
    orvd::integrators::ContinuousStateErrorTolerances tolerances) {
    return std::make_unique<
        orvd::integrators::Radau5ContinuousStateAdvancer>(
        rhs, initial_time_seconds, std::move(initial_continuous_state),
        std::move(tolerances));
}

struct CorrectedRhs final : orvd::integrators::ContinuousStateRhs {
    struct Retry {};
    struct Fatal { double start; };
    int attempts{};

    int continuous_state_size() const override { return 1; }
    bool corrects_step_ends() const override { return true; }

    void CalcTimeDerivatives(double, const Eigen::Ref<const Eigen::VectorXd>&,
                             Eigen::Ref<Eigen::VectorXd> rates) override {
        rates.setOnes();
    }

    void CalcStepEndCorrection(
        const Eigen::Ref<const Eigen::VectorXd>& start, double,
        const Eigen::Ref<const Eigen::VectorXd>& candidate,
        Eigen::Ref<Eigen::VectorXd> correction) override {
        ++attempts;
        if (attempts == 1) throw Retry{};
        if (attempts != 2) throw Fatal{start[0]};
        correction[0] = 2.0 - candidate[0];
    }

    bool IsRecoverableFailure(const std::exception_ptr& error) const noexcept override {
        try {
            std::rethrow_exception(error);
        } catch (const Retry&) {
            return true;
        } catch (...) {
            return false;
        }
    }
};

int CheckCorrectionFailures() {
    CorrectedRhs rhs;
    auto steps = MakeRadau5Advancer(rhs, 0.0, Eigen::VectorXd::Ones(1),
                                    {1e-7, Eigen::VectorXd::Constant(1, 1e-9)});
    Eigen::VectorXd state(1);
    double accepted_time = 0.0;
    try {
        accepted_time = steps->AdvanceOneInternalStepToward(0.1, state).end_time_seconds;
        if (rhs.attempts != 2 || state[0] != 2.0) {
            std::printf("Radau5 did not retry and apply the correction\n");
            return 1;
        }
        (void)steps->AdvanceOneInternalStepToward(0.1, state);
    } catch (const CorrectedRhs::Fatal& failure) {
        if (rhs.attempts == 3 && failure.start == 2.0 && state[0] == 2.0 &&
            steps->current_time_seconds() == accepted_time)
            return 0;
    } catch (...) {
        std::printf("Radau5 changed the correction exception type\n");
        return 1;
    }
    std::printf("Radau5 did not preserve correction failures and the last accepted state\n");
    return 1;
}

struct FailingBatch final : orvd::integrators::ContinuousStateRhs,
                            orvd::integrators::internal::DerivativeBatch {
    struct Retry { int attempt; };
    struct Fatal { int column; };
    enum class Outcome { kRecover, kExhaust, kEarlierFatal, kBatchFailure };
    Outcome outcome{};
    int calls{};
    std::array<std::exception_ptr, 3> failures;

    int continuous_state_size() const override { return 3; }
    int point_size() const noexcept override { return 3; }
    int requested_worker_count() const noexcept override { return 3; }

    void CalcTimeDerivatives(double, const Eigen::Ref<const Eigen::VectorXd>&,
                             Eigen::Ref<Eigen::VectorXd> rates) override {
        rates.setOnes();
    }

    bool IsRecoverableFailure(const std::exception_ptr& error) const noexcept override {
        try {
            std::rethrow_exception(error);
        } catch (const Retry&) {
            return true;
        } catch (...) {
            return false;
        }
    }

    orvd::integrators::internal::DerivativeBatchResult Evaluate(
        double, const Eigen::Ref<const Eigen::VectorXd>&,
        const Eigen::Ref<const Eigen::MatrixXd>& points,
        Eigen::Ref<Eigen::MatrixXd> rates) override {
        ++calls;
        if (outcome == Outcome::kBatchFailure) throw Fatal{-1};
        rates.setOnes();
        failures.fill(nullptr);
        if (calls == 1) {
            failures[0] = std::make_exception_ptr(Retry{calls});
            failures[1] = std::make_exception_ptr(Fatal{1});
            failures[2] = std::make_exception_ptr(Fatal{2});
        } else if (outcome == Outcome::kExhaust) {
            failures[0] = std::make_exception_ptr(Retry{calls});
        } else if (outcome == Outcome::kEarlierFatal) {
            failures[0] = std::make_exception_ptr(Fatal{0});
        }
        return {.attempted_right_hand_side_evaluation_count = points.cols(),
                .failures = std::span(failures).first(points.cols())};
    }
};

int CheckBatchExceptions() {
    using Outcome = FailingBatch::Outcome;
    for (auto outcome : {Outcome::kRecover, Outcome::kExhaust, Outcome::kEarlierFatal,
                         Outcome::kBatchFailure}) {
        FailingBatch rhs;
        rhs.outcome = outcome;
        orvd::integrators::Radau5ContinuousStateAdvancer steps(
            rhs, 0.0, Eigen::Vector3d::Zero(), {1e-7, Eigen::Vector3d::Constant(1e-9)}, &rhs);
        Eigen::Vector3d state = Eigen::Vector3d::Ones();
        bool correct = false;
        try {
            (void)steps.AdvanceOneInternalStepToward(0.1, state);
        } catch (const FailingBatch::Fatal& failure) {
            correct = (outcome == Outcome::kRecover && failure.column == 1 && rhs.calls == 2) ||
                      (outcome == Outcome::kEarlierFatal && failure.column == 0) ||
                      (outcome == Outcome::kBatchFailure && failure.column == -1);
        } catch (const FailingBatch::Retry& failure) {
            correct = outcome == Outcome::kExhaust && failure.attempt == 5;
        } catch (...) {
        }
        if (!correct || steps.current_time_seconds() != 0.0 || state != Eigen::Vector3d::Ones()) {
            std::printf("Radau5 lost the original exception of the first failing column\n");
            return 1;
        }
    }
    return 0;
}

}  // namespace

int main() {
    const int failure_count =
        CheckBatchExceptions() + CheckCorrectionFailures() +
        orvd::integrators::test::RunContinuousStateAdvancerContract(
            &MakeRadau5Advancer) +
        orvd::integrators::test::RunContinuousStateFailureContract(
            &MakeRadau5Advancer,
            orvd::integrators::ContinuousStateNumericalFailure::Reason::
                kNonFiniteRightHandSide,
            static_cast<int>(
                orvd::radau5::Failure::Reason::kNonFiniteRhs));
    if (failure_count != 0) {
        std::printf(
            "Radau5 continuous-state advancer contract checks failed: %d\n",
            failure_count);
        return 1;
    }
    std::printf(
        "Radau5 continuous-state advancer contract checks passed\n");
    return 0;
}
