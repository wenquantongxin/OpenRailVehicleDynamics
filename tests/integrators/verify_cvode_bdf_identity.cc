#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <stdexcept>

#include <Eigen/Dense>

#include "cvode_continuous_state_advancer.h"
#include "derivative_batch.h"

namespace {

using orvd::integrators::BdfJacobianIncrementRule;
using orvd::integrators::ContinuousStateErrorTolerances;
using orvd::integrators::ContinuousStateRhs;
using orvd::integrators::CvodeContinuousStateAdvancer;
using orvd::integrators::internal::MaximumBdfOrder;

int failure_count = 0;

void Expect(bool condition, const char* description) {
    if (!condition) {
        std::printf("FAIL %s\n", description);
        ++failure_count;
    }
}

void ExpectNear(double actual, double expected, double tolerance,
                const char* description) {
    if (!std::isfinite(actual) || !std::isfinite(expected) ||
        !(std::abs(actual - expected) <= tolerance)) {
        std::printf("FAIL %s: actual=%.17g expected=%.17g tolerance=%.3g\n",
                    description, actual, expected, tolerance);
        ++failure_count;
    }
}

ContinuousStateErrorTolerances MakeTolerances() {
    return ContinuousStateErrorTolerances(
        1.0e-11, Eigen::VectorXd::Constant(2, 1.0e-13));
}

class LinearOscillatorRhs final : public ContinuousStateRhs {
   public:
    explicit LinearOscillatorRhs(double angular_frequency)
        : angular_frequency_(angular_frequency) {}

    int continuous_state_size() const override { return 2; }

    void CalcTimeDerivatives(
        double, const Eigen::Ref<const Eigen::VectorXd>& state,
        Eigen::Ref<Eigen::VectorXd> derivatives) override {
        derivatives[0] = state[1];
        derivatives[1] =
            -angular_frequency_ * angular_frequency_ * state[0];
    }

   private:
    double angular_frequency_;
};

Eigen::Vector2d OscillatorState(double initial_time,
                                const Eigen::Vector2d& initial,
                                double angular_frequency, double time) {
    const double phase = angular_frequency * (time - initial_time);
    return Eigen::Vector2d(
        initial[0] * std::cos(phase) +
            initial[1] * std::sin(phase) / angular_frequency,
        -initial[0] * angular_frequency * std::sin(phase) +
            initial[1] * std::cos(phase));
}

void ExpectStateNear(const Eigen::VectorXd& actual,
                     const Eigen::Vector2d& expected,
                     const char* description) {
    const double scale = std::max(1.0, expected.cwiseAbs().maxCoeff());
    const double tolerance = 1.0e-8 * scale;
    ExpectNear(actual[0], expected[0], tolerance, description);
    ExpectNear(actual[1], expected[1], tolerance, description);
}

int AdvanceFullyAndObserveMaximumOrder(
    CvodeContinuousStateAdvancer& advancer, double stop_time_seconds) {
    constexpr std::size_t kMaximumSteps = 1'000'000;
    Eigen::VectorXd endpoint(advancer.continuous_state_size());
    int maximum_observed_order = 0;
    for (std::size_t step = 0; step < kMaximumSteps; ++step) {
        if (!(advancer.current_time_seconds() < stop_time_seconds)) {
            return maximum_observed_order;
        }
        const auto result = advancer.AdvanceOneInternalStepToward(
            stop_time_seconds, endpoint);
        maximum_observed_order = std::max(
            maximum_observed_order,
            advancer.last_bdf_order());
        if (result.reached_stop) return maximum_observed_order;
    }
    Expect(false, "the BDF identity test exceeded its internal-step guard");
    return maximum_observed_order;
}

void CheckFirstRequestAfterControlTick() {
    struct SwitchedRhs final : ContinuousStateRhs {
        bool active{};
        int continuous_state_size() const override { return 1; }
        void CalcTimeDerivatives(double time, const Eigen::Ref<const Eigen::VectorXd>& y,
                                 Eigen::Ref<Eigen::VectorXd> result) override {
            const double damping = active || time < 0.5 ? 32.0 : 0.0;
            result[0] = (active ? 1.0 : 0.0) - damping * y[0];
        }
    } rhs;
    Eigen::VectorXd state = Eigen::VectorXd::Zero(1);
    CvodeContinuousStateAdvancer advancer(
        rhs, 0.0, state, {0.0, Eigen::VectorXd::Ones(1)}, MaximumBdfOrder::kSecond,
        BdfJacobianIncrementRule::kCvode, 1);
    // Keep y = 0 while J changes from -32 to zero. Borrowing the first
    // matrix would avoid the convergence failure below.
    for (int i = 1; i <= 64; ++i)
        AdvanceFullyAndObserveMaximumOrder(advancer, i / 64.0);
    Expect(advancer.integration_statistics().jacobian_evaluation_count >= 2,
           "the first tick computes a replacement Jacobian");
    rhs.active = true;
    advancer.ReinitializeForHeldTorqueTick(1.0, state);
    // The first trial has h = 1/8. With the borrowed zero Jacobian the
    // iteration multiplies errors by -4. At h/4 the new J = -32 solves it.
    const auto step = advancer.AdvanceOneInternalStepToward(5.0, state);
    const auto work = advancer.integration_statistics();
    Expect(work.nonlinear_solver_convergence_failure_count == 1 &&
               work.error_test_failure_count == 0 && step.end_time_seconds == 1.0 + 1.0 / 32 &&
               state[0] == 1.0 / 64,
           "a stale Jacobian causes one convergence failure and a quarter-step retry");
    Expect(work.jacobian_evaluation_count == 2 && work.previous_tick_jacobian_reuse_count == 1 &&
               work.linear_solver_right_hand_side_evaluation_count == 1,
           "the retry computes a fresh column");
    advancer.ReinitializeForHeldTorqueTick(step.end_time_seconds, state);
    (void)advancer.AdvanceOneInternalStepToward(5.0, state);
    Expect(advancer.integration_statistics().previous_tick_jacobian_reuse_count == 1 &&
               advancer.integration_statistics().nonlinear_solver_convergence_failure_count == 0,
           "the next tick borrows the replacement Jacobian");
}

class SupportedMass final : public ContinuousStateRhs {
   public:
    static constexpr double kMass = 10.0;
    static constexpr double kStiffness = 4.0e5;
    static constexpr double kDamping = 2.0e4;

    int continuous_state_size() const override { return 2; }

    void CalcTimeDerivatives(
        double, const Eigen::Ref<const Eigen::VectorXd>& state,
        Eigen::Ref<Eigen::VectorXd> derivatives) override {
        // Downward displacement from equilibrium. Keep the two nearly equal forces.
        const double weight = kMass * 9.81;
        const double support = weight + kStiffness * state[0] + kDamping * state[1];
        derivatives[0] = state[1];
        derivatives[1] = (weight - support) / kMass;
    }
};

void CheckNearEquilibrium(MaximumBdfOrder order, double relative, double position) {
    SupportedMass rhs;
    constexpr double offset = 1.0e-13;
    const Eigen::Vector2d absolute(position, relative);
    CvodeContinuousStateAdvancer advancer(
        rhs, 0.0, Eigen::Vector2d(offset, 0.0),
        ContinuousStateErrorTolerances(relative, absolute), order,
        BdfJacobianIncrementRule::kToleranceRatio);
    AdvanceFullyAndObserveMaximumOrder(advancer, 1.0);
    Expect(advancer.integration_statistics().nonlinear_solver_convergence_failure_count == 0,
           "the supported mass settles without a nonlinear convergence failure");

    // Overdamped response after one second, released from rest.
    const double decay = rhs.kDamping / (2 * rhs.kMass);
    const double split = std::sqrt(decay * decay - rhs.kStiffness / rhs.kMass);
    const double slow = -decay + split;
    const double fast = -decay - split;
    const double x = offset * (slow * std::exp(fast) - fast * std::exp(slow)) / (slow - fast);
    const double v = offset * slow * fast * (std::exp(fast) - std::exp(slow)) / (slow - fast);
    Eigen::Vector2d state;
    advancer.CopyCurrentState(state);
    ExpectNear(state[0], x, absolute[0] + relative * std::abs(x), "supported mass displacement");
    ExpectNear(state[1], v, absolute[1] + relative * std::abs(v), "supported mass velocity");
}

class RecordingColumns final : public orvd::integrators::internal::DerivativeBatch {
   public:
    int point_size() const noexcept override { return 2; }
    int requested_worker_count() const noexcept override { return 1; }

    orvd::integrators::internal::DerivativeBatchResult Evaluate(
        double, const Eigen::Ref<const Eigen::VectorXd>& state,
        const Eigen::Ref<const Eigen::MatrixXd>& points,
        Eigen::Ref<Eigen::MatrixXd> derivatives) override {
        observed = points.diagonal() - state;
        // The oscillator at zero frequency has derivatives (v, 0).
        derivatives.row(0) = points.row(1);
        derivatives.row(1).setZero();
        return {.attempted_right_hand_side_evaluation_count = 2, .failures = failures};
    }

    Eigen::Vector2d observed = Eigen::Vector2d::Zero();
    std::array<std::exception_ptr, 2> failures{};
};

class ConstantRhs final : public ContinuousStateRhs {
   public:
    explicit ConstantRhs(const Eigen::VectorXd& value) : value_(value) {}
    int continuous_state_size() const override { return static_cast<int>(value_.size()); }
    void CalcTimeDerivatives(double, const Eigen::Ref<const Eigen::VectorXd>&,
                             Eigen::Ref<Eigen::VectorXd> derivatives) override {
        derivatives = value_;
    }

   private:
    Eigen::VectorXd value_;
};

struct FirstColumns final : orvd::integrators::internal::DerivativeBatch {
    explicit FirstColumns(ContinuousStateRhs& rhs) : serial(rhs, 2) {}
    int point_size() const noexcept override { return 2; }
    int requested_worker_count() const noexcept override { return 1; }
    orvd::integrators::internal::DerivativeBatchResult Evaluate(
        double time, const Eigen::Ref<const Eigen::VectorXd>& state,
        const Eigen::Ref<const Eigen::MatrixXd>& points,
        Eigen::Ref<Eigen::MatrixXd> derivatives) override {
        at = time;
        baseline = state;
        trials = points;
        return serial.Evaluate(time, state, points, derivatives);
    }

    orvd::integrators::internal::SerialDerivativeBatch serial;
    double at{};
    Eigen::Vector2d baseline = Eigen::Vector2d::Zero();
    Eigen::Matrix2d trials = Eigen::Matrix2d::Zero();
};

void CheckCvodeIncrements(MaximumBdfOrder order) {
    constexpr double u = std::numeric_limits<double>::epsilon();
    for (const double relative : {0x1p-30, 0x1p-20, 0.0}) {
        const bool moving = relative == 0.0;
        ConstantRhs rhs(Eigen::Vector2d(moving ? 1.0 : 0.0, 0.0));
        FirstColumns columns(rhs);
        const Eigen::Vector2d absolute = moving ? Eigen::Vector2d(1.0, 0.25)
                                                : Eigen::Vector2d(0x1p-25, 0x1p-22);
        CvodeContinuousStateAdvancer advancer(
            rhs, 0.0, Eigen::Vector2d(moving ? 0.0 : -128.0, 0.0),
            ContinuousStateErrorTolerances(relative, absolute), order);
        orvd::integrators::internal::DenseFiniteDifferenceJacobianRegistration::Attach(
            advancer, columns);
        Eigen::Vector2d endpoint;
        const auto step = advancer.AdvanceOneInternalStepToward(1.0, endpoint);
        const auto work = advancer.integration_statistics();
        const double h = step.end_time_seconds;
        Expect(h > 0 && h < 1 && columns.at == h && work.jacobian_evaluation_count == 1 &&
                   work.linear_solver_right_hand_side_evaluation_count == 2 &&
                   work.error_test_failure_count == 0 &&
                   work.nonlinear_solver_convergence_failure_count == 0,
               "the first trial must form exactly one two-column Jacobian and succeed");

        // Compare the points after addition. The second component starts at zero,
        // so its perturbation retains every bit of the weighted lower bound.
        const Eigen::Vector2d base(moving ? h : -128.0, 0.0);
        Eigen::Matrix2d expected = base.replicate<1, 2>();
        if (moving) {
            expected(0, 0) += h * std::sqrt(u);
            expected(1, 1) = (1000.0 * h * u * 2 * std::sqrt(0.5)) / 4;
        } else {
            expected(0, 0) += relative == 0x1p-30 ? 128 * std::sqrt(u) : 128 * relative + 0x1p-25;
            expected(1, 1) = 0x1p-22;
        }
        if (std::memcmp(columns.baseline.data(), base.data(), 2 * sizeof(double)) ||
            std::memcmp(columns.trials.data(), expected.data(), 4 * sizeof(double))) {
            std::printf("BDF%d r=%a h=%a: diagonal points (%a, %a), expected (%a, %a)\n",
                        static_cast<int>(order), relative, h, columns.trials(0, 0),
                        columns.trials(1, 1), expected(0, 0), expected(1, 1));
            Expect(false, "CVODE baseline and ordered trial points must match bit for bit");
        }
    }
}

void CheckMatrixUpdates(MaximumBdfOrder order) {
    ConstantRhs rhs(Eigen::VectorXd::Zero(1));
    CvodeContinuousStateAdvancer advancer(
        rhs, 0.0, Eigen::VectorXd::Zero(1),
        ContinuousStateErrorTolerances(0.0, Eigen::VectorXd::Ones(1)), order);
    Eigen::VectorXd endpoint(1);
    double h = 0.0;
    // n counts completed steps. Halve the step twice to force setups when
    // the Jacobian formed at n=60 is exactly 50 and 51 steps old.
    for (int n = 0; n <= 111; ++n) {
        if (n == 110 || n == 111) h /= 2;
        const double target = n == 0 ? 1.0 : advancer.current_time_seconds() + h;
        const auto before = advancer.integration_statistics();
        const auto step = advancer.AdvanceOneInternalStepToward(target, endpoint);
        const auto after = advancer.integration_statistics();
        if (n == 0) h = step.end_time_seconds;
        const bool setup = n % 30 == 0 || n >= 110;
        const bool refresh = n == 0 || n == 60 || n == 111;
        const auto setups = after.linear_solver_setup_count - before.linear_solver_setup_count;
        const auto updates = after.jacobian_evaluation_count - before.jacobian_evaluation_count;
        if (step.reached_stop != (n != 0) || advancer.last_bdf_order() != 1 ||
            after.successful_internal_step_count != before.successful_internal_step_count + 1 ||
            after.error_test_failure_count || after.nonlinear_solver_convergence_failure_count ||
            setups != setup || updates != refresh) {
            std::printf("BDF%d n=%d target=%a reached=%a order=%d setups=%zu Jacobians=%zu\n",
                        static_cast<int>(order), n, target, step.end_time_seconds,
                        advancer.last_bdf_order(), static_cast<std::size_t>(setups),
                        static_cast<std::size_t>(updates));
            Expect(false, "unexpected linear setup or Jacobian update on the first-order grid");
            return;
        }
    }
}

void CheckSerialFailure() {
    struct Refusal final : ContinuousStateRhs {
        int continuous_state_size() const override { return 2; }
        void CalcTimeDerivatives(double, const Eigen::Ref<const Eigen::VectorXd>&,
                                 Eigen::Ref<Eigen::VectorXd>) override {
            throw std::runtime_error("trial refused");
        }
    } rhs;
    orvd::integrators::internal::SerialDerivativeBatch batch(rhs, rhs.continuous_state_size());
    const Eigen::Matrix2d points = Eigen::Matrix2d::Identity();
    Eigen::Matrix2d derivatives;
    const auto result = batch.Evaluate(0.0, Eigen::Vector2d::Zero(), points, derivatives);
    Expect(result.attempted_right_hand_side_evaluation_count == 1 &&
               result.failures.size() == 1 && result.failures.front(),
           "an untried point must have no entry after a serial failure");
}

void CheckFirstFailedColumn(MaximumBdfOrder order) {
    struct Failure {
        int column;
    };
    LinearOscillatorRhs rhs(1.0);
    RecordingColumns columns;
    columns.failures[1] = std::make_exception_ptr(Failure{1});
    columns.failures[0] = std::make_exception_ptr(Failure{0});
    CvodeContinuousStateAdvancer advancer(
        rhs, 0.0, Eigen::Vector2d(1.0, 0.0), MakeTolerances(), order);
    orvd::integrators::internal::DenseFiniteDifferenceJacobianRegistration::Attach(
        advancer, columns);
    Eigen::VectorXd endpoint(2);
    try {
        (void)advancer.AdvanceOneInternalStepToward(1.0, endpoint);
        Expect(false, "a failed column must stop the advance");
    } catch (const Failure& failure) {
        Expect(failure.column == 0, "BDF reports the lowest failed column");
        Expect(advancer.integration_statistics().linear_solver_right_hand_side_evaluation_count == 2,
               "BDF counts both attempts before reporting the failure");
    }
}

void CheckToleranceRatioIncrements(MaximumBdfOrder order) {
    const double root = std::sqrt(std::numeric_limits<double>::epsilon());
    for (double relative : {1.0e-6, 1.0e-8, 0.0}) {
        LinearOscillatorRhs rhs(0.0);
        RecordingColumns columns;
        const double scale = relative == 0.0 ? 1.0e-6 : relative;
        CvodeContinuousStateAdvancer advancer(
            rhs, 0.0, Eigen::Vector2d(-128.0, 0.0),
            ContinuousStateErrorTolerances(relative, Eigen::Vector2d(0.1 * scale, 4.0 * scale)),
            order, BdfJacobianIncrementRule::kToleranceRatio);
        orvd::integrators::internal::DenseFiniteDifferenceJacobianRegistration::Attach(
            advancer, columns);
        AdvanceFullyAndObserveMaximumOrder(advancer, 1.0);
        Expect(columns.observed[0] == root * 128.0, "large displacement sets its own scale");
        Expect(columns.observed[1] == 4.0 * (relative == 0.0 ? scale : root),
               "zero velocity uses the tolerance ratio or the absolute tolerance");
    }
}

void CheckPerInstanceBdfOrderIdentity() {
    constexpr double kInitialTime = 0.0;
    constexpr double kFirstTargetTime = 2.0;
    constexpr double kSecondTargetTime = 4.0;
    constexpr double kAngularFrequency = 2.3;
    const Eigen::Vector2d initial_state(0.8, -0.25);

    LinearOscillatorRhs default_rhs(kAngularFrequency);
    CvodeContinuousStateAdvancer default_advancer(
        default_rhs, kInitialTime, initial_state, MakeTolerances(), MaximumBdfOrder::kSecond);
    Expect(default_advancer.integration_statistics()
                   .requested_dense_finite_difference_jacobian_worker_count ==
               1,
           "the second-order CVODE recipe retains its serial Jacobian identity");
    Expect((default_advancer).configured_maximum_bdf_order() == 2,
           "the second-order CVODE construction retains the second-order identity");
    const int maximum_default_order = AdvanceFullyAndObserveMaximumOrder(
        default_advancer, kFirstTargetTime);
    Expect(maximum_default_order > 0 && maximum_default_order <= 2,
           "the second-order CVODE instance never exceeds second order");
    Eigen::VectorXd default_first_endpoint(2);
    default_advancer.CopyCurrentState(default_first_endpoint);
    default_advancer.ReinitializeAfterExternalChange(
        kFirstTargetTime, default_first_endpoint);
    Expect((default_advancer).configured_maximum_bdf_order() == 2,
           "CVODE reinitialization preserves the second-order identity");
    const int maximum_reinitialized_default_order =
        AdvanceFullyAndObserveMaximumOrder(default_advancer,
                                           kSecondTargetTime);
    Expect(maximum_reinitialized_default_order > 0 &&
               maximum_reinitialized_default_order <= 2,
           "the reinitialized second-order CVODE instance remains second order");

    LinearOscillatorRhs fifth_order_rhs(kAngularFrequency);
    std::unique_ptr<CvodeContinuousStateAdvancer> fifth_order_advancer =
        std::make_unique<CvodeContinuousStateAdvancer>(
            fifth_order_rhs, kInitialTime, initial_state, MakeTolerances(), MaximumBdfOrder::kFifth);
    Expect(fifth_order_advancer->integration_statistics()
                   .requested_dense_finite_difference_jacobian_worker_count ==
               1,
           "the fifth-order CVODE recipe retains its serial Jacobian identity");
    Expect((*fifth_order_advancer).configured_maximum_bdf_order() == 5,
           "the fifth-order CVODE construction retains the fifth-order identity");
    const int maximum_fifth_order = AdvanceFullyAndObserveMaximumOrder(
        *fifth_order_advancer, kFirstTargetTime);
    Expect(maximum_fifth_order >= 3 && maximum_fifth_order <= 5,
           "the fifth-order CVODE instance actually advances above order two");

    Eigen::VectorXd first_endpoint(2);
    fifth_order_advancer->CopyCurrentState(first_endpoint);
    ExpectStateNear(first_endpoint,
                    OscillatorState(kInitialTime, initial_state,
                                    kAngularFrequency, kFirstTargetTime),
                    "the fifth-order endpoint matches the analytic solution");

    fifth_order_advancer->ReinitializeAfterExternalChange(
        kFirstTargetTime, first_endpoint);
    Expect((*fifth_order_advancer).configured_maximum_bdf_order() == 5,
           "CVODE reinitialization preserves the fifth-order identity");
    const int maximum_reinitialized_order = AdvanceFullyAndObserveMaximumOrder(
        *fifth_order_advancer, kSecondTargetTime);
    Expect(maximum_reinitialized_order >= 3 &&
               maximum_reinitialized_order <= 5,
           "the reinitialized fifth-order instance advances above order two");

    Eigen::VectorXd second_endpoint(2);
    fifth_order_advancer->CopyCurrentState(second_endpoint);
    ExpectStateNear(second_endpoint,
                    OscillatorState(kInitialTime, initial_state,
                                    kAngularFrequency, kSecondTargetTime),
                    "the reinitialized fifth-order endpoint remains accurate");
}

}  // namespace

int main() {
    CheckFirstRequestAfterControlTick();
    CheckPerInstanceBdfOrderIdentity();
    CheckSerialFailure();
    Expect(orvd::integrators::CvodeBdf2Configuration{MakeTolerances()}.jacobian_increment_rule ==
               BdfJacobianIncrementRule::kCvode, "BDF2 defaults to the CVODE increment rule");
    Expect(orvd::integrators::CvodeBdf5Configuration{MakeTolerances()}.jacobian_increment_rule ==
               BdfJacobianIncrementRule::kCvode, "BDF5 defaults to the CVODE increment rule");
    for (auto order : {MaximumBdfOrder::kSecond, MaximumBdfOrder::kFifth}) {
        CheckCvodeIncrements(order);
        CheckMatrixUpdates(order);
        CheckNearEquilibrium(order, 1.0e-6, 1.0e-7);
        CheckNearEquilibrium(order, 1.0e-8, 1.0e-9);
        CheckToleranceRatioIncrements(order);
        CheckFirstFailedColumn(order);
    }
    if (failure_count != 0) {
        std::printf("CVODE BDF identity checks failed: %d\n", failure_count);
        return 1;
    }
    std::printf("CVODE BDF identity checks passed\n");
    return 0;
}
