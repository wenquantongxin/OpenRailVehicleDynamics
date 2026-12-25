#include "continuous_state_advancer_contract.h"

#include <cstdio>
#include <exception>
#include <memory>
#include <utility>

#include <Eigen/Dense>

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

}  // namespace

int main() {
    const int failure_count =
        CheckCorrectionFailures() +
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
