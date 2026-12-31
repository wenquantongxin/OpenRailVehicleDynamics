#include "continuous_state_advancer_contract.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "cvode_continuous_state_advancer.h"

namespace {

std::unique_ptr<orvd::integrators::ContinuousStateAdvancer>
MakeCvodeAdvancer(
    orvd::integrators::ContinuousStateRhs& rhs,
    double initial_time_seconds,
    Eigen::VectorXd initial_continuous_state,
    orvd::integrators::ContinuousStateErrorTolerances tolerances) {
    return std::make_unique<
        orvd::integrators::CvodeContinuousStateAdvancer>(
        rhs, initial_time_seconds, std::move(initial_continuous_state),
        std::move(tolerances), orvd::integrators::internal::MaximumBdfOrder::kSecond);
}

using orvd::integrators::ContinuousStateIntegrationStatistics;
using orvd::integrators::ContinuousStateNumericalFailure;
using orvd::integrators::internal::MaximumBdfOrder;

struct Refusal {
    std::size_t trial;
};

struct TrialRhs final : orvd::integrators::ContinuousStateRhs {
    double start{}, rate{};
    std::size_t refusals{}, calls{};
    std::vector<double> trials;

    int continuous_state_size() const override { return 1; }

    void CalcTimeDerivatives(double t, const Eigen::Ref<const Eigen::VectorXd>&,
                             Eigen::Ref<Eigen::VectorXd> derivative) override {
        ++calls;
        // CVODE may read the old endpoint again after an error-test failure.
        const bool active = start > 0 && t > start;
        if (active && (trials.empty() || t != trials.back())) {
            trials.push_back(t);
            if (trials.size() <= refusals) throw Refusal{trials.size()};
        }
        derivative[0] = active ? rate : 0.0;
    }

    bool IsRecoverableFailure(const std::exception_ptr& failure) const noexcept override {
        try {
            std::rethrow_exception(failure);
        } catch (const Refusal&) {
            return true;
        } catch (...) {
            return false;
        }
    }
};

auto Work(const ContinuousStateIntegrationStatistics& s) {
    return std::array{s.successful_internal_step_count, s.right_hand_side_evaluation_count,
                      s.linear_solver_right_hand_side_evaluation_count, s.error_test_failure_count,
                      s.nonlinear_solver_iteration_count,
                      s.nonlinear_solver_convergence_failure_count,
                      s.linear_solver_setup_count, s.jacobian_evaluation_count};
}

bool CheckRetryLimit(MaximumBdfOrder order, double r, std::size_t errors, std::size_t refusals) {
    TrialRhs rhs;
    Eigen::VectorXd state = Eigen::VectorXd::Zero(1);
    orvd::integrators::CvodeContinuousStateAdvancer advancer(
        rhs, 0.0, state, {0.0, Eigen::VectorXd::Ones(1)}, order);
    const double h = advancer.AdvanceOneInternalStepToward(1.0, state).end_time_seconds;
    const auto before = advancer.integration_statistics();
    if (!(h > 0 && h < 1) || !advancer.dense_output_interval() ||
        advancer.last_bdf_order() != 1 || before.error_test_failure_count ||
        before.nonlinear_solver_convergence_failure_count) {
        std::cerr << "Expected a first-order step with dense data at H=" << h << '\n';
        return false;
    }
    // Start the jump only after initial step selection. At order one and unit
    // absolute tolerance the first trial of width h has error indicator r.
    rhs.start = h;
    rhs.rate = 2 * r / h;
    rhs.refusals = refusals;
    const bool stop = errors == 7 || refusals == 10;
    const std::size_t accepted = stop ? 0 : 1;
    Eigen::VectorXd output = Eigen::VectorXd::Constant(1, -1.0);
    bool expected_result = false;
    try {
        const auto step = advancer.AdvanceOneInternalStepToward(2 * h, output);
        const double exact = rhs.rate * (step.end_time_seconds - h);
        expected_result = !stop && step.start_time_seconds == h && step.end_time_seconds > h &&
                          step.end_time_seconds < 2 * h && !step.reached_stop &&
                          (errors ? std::abs(output[0] - exact) <= 1.0 : output[0] == 0.0);
    } catch (const ContinuousStateNumericalFailure& failure) {
        expected_result =
            errors == 7 && failure.backend_code() == -3 &&
            failure.reason() == ContinuousStateNumericalFailure::Reason::kRepeatedErrorTestFailure;
    } catch (const Refusal& failure) {
        expected_result = refusals == 10 && failure.trial == 10;
    }
    const auto after = advancer.integration_statistics();
    const auto error_count = after.error_test_failure_count - before.error_test_failure_count;
    const auto convergence_count = after.nonlinear_solver_convergence_failure_count -
                                   before.nonlinear_solver_convergence_failure_count;
    const auto fail = [&](const char* message) {
        std::cerr << "BDF" << static_cast<int>(order) << " R=" << r << " refusals=" << refusals
                  << ": " << message << ", errors=" << error_count
                  << " convergence failures=" << convergence_count << " H=" << std::hexfloat << h
                  << " trials:";
        for (double t : rhs.trials) std::cerr << ' ' << t;
        std::cerr << std::defaultfloat << '\n';
        return false;
    };
    if (!expected_result || error_count != errors || convergence_count != refusals ||
        after.successful_internal_step_count != before.successful_internal_step_count + accepted ||
        rhs.trials.size() != errors + refusals + accepted)
        return fail("unexpected outcome or retry counts");
    for (std::size_t i = 1; i < rhs.trials.size(); ++i)
        if (!(rhs.trials[i] < rhs.trials[i - 1])) return fail("trial did not shrink");
    if (!stop) return true;

    Eigen::VectorXd observed(1);
    advancer.CopyCurrentState(observed);
    if (output[0] != -1.0 || advancer.current_time_seconds() != h ||
        std::memcmp(state.data(), observed.data(), sizeof(double)) != 0 ||
        advancer.dense_output_interval())
        return fail("failed step changed output or retained dense data");
    const auto calls = rhs.calls;
    for (double target : {h, 2 * h}) {
        try {
            (void)advancer.AdvanceOneInternalStepToward(target, output);
            return fail("advance allowed before reinitialization");
        } catch (const std::logic_error&) {
        }
        if (output[0] != -1.0 || calls != rhs.calls ||
            Work(after) != Work(advancer.integration_statistics()))
            return fail("blocked call performed work");
    }
    rhs.start = 0;
    advancer.ReinitializeAfterExternalChange(h, state);
    if (Work(advancer.integration_statistics()) != Work({})) return fail("work was not reset");
    const auto next = advancer.AdvanceOneInternalStepToward(2 * h, output);
    if (next.start_time_seconds != h || next.end_time_seconds <= h || output[0] != 0)
        return fail("did not resume from the accepted endpoint");
    return true;
}

}  // namespace

int main() {
    // SUNDIALS 7.7.0 reports a normal-return, non-finite RHS through
    // CV_CONV_FAILURE.
    constexpr int kCvodeConvergenceFailureCode = -4;
    const int failure_count =
        orvd::integrators::test::RunContinuousStateAdvancerContract(
            &MakeCvodeAdvancer) +
        orvd::integrators::test::RunContinuousStateFailureContract(
            &MakeCvodeAdvancer,
            orvd::integrators::ContinuousStateNumericalFailure::Reason::
                kRepeatedNonlinearConvergenceFailure,
            kCvodeConvergenceFailureCode);
    if (failure_count != 0) {
        std::printf(
            "CVODE continuous-state advancer contract checks failed: %d\n",
            failure_count);
        return 1;
    }
    for (auto order : {MaximumBdfOrder::kSecond, MaximumBdfOrder::kFifth}) {
        if (!CheckRetryLimit(order, 3e5, 6, 0) || !CheckRetryLimit(order, 3e6, 7, 0) ||
            !CheckRetryLimit(order, 0, 0, 9) || !CheckRetryLimit(order, 0, 0, 10))
            return 1;
    }
    std::printf("CVODE continuous-state advancer contract checks passed\n");
    return 0;
}
