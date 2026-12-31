#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <cvode/cvode.h>
#include <cvode/cvode_ls.h>
#include <nvector/nvector_serial.h>
#include <sundials/sundials_context.h>
#include <sunlinsol/sunlinsol_dense.h>
#include <sunmatrix/sunmatrix_dense.h>

#include "cvode_continuous_state_advancer.h"

namespace {
using Eigen::VectorXd;
using orvd::integrators::ContinuousStateIntegrationStatistics;
using orvd::integrators::internal::MaximumBdfOrder;

void Check(int flag) {
    if (flag != CV_SUCCESS) throw std::runtime_error("SUNDIALS flag " + std::to_string(flag));
}

struct Call {
    double time;
    VectorXd state, derivative;
};

struct Rhs final : orvd::integrators::ContinuousStateRhs {
    explicit Rhs(int size) : n(size) {}
    int continuous_state_size() const override { return n; }

    void CalcTimeDerivatives(double t, const Eigen::Ref<const VectorXd>& y,
                             Eigen::Ref<VectorXd> f) override {
        if (n == 1) {
            f[0] = jump_time > 0 && t > jump_time ? 6e5 / jump_time : 0;
        } else {
            // The zero component exposes the increment without rounding it into a large state.
            f << y[1], -y[0] - y[0] * y[0] * y[0], 0.0;
        }
        calls.push_back({t, y, f});
    }

    static int Evaluate(double t, N_Vector y, N_Vector f, void* data) noexcept {
        auto& rhs = *static_cast<Rhs*>(data);
        try {
            rhs.CalcTimeDerivatives(t, Eigen::Map<const VectorXd>(NV_DATA_S(y), rhs.n),
                                   Eigen::Map<VectorXd>(NV_DATA_S(f), rhs.n));
            return 0;
        } catch (...) {
            return -1;
        }
    }

    int n;
    double jump_time{};
    std::vector<Call> calls;
};

struct Native {
    Native() = default;
    Native(const Native&) = delete;
    Native& operator=(const Native&) = delete;
    SUNContext context{};
    N_Vector state{}, absolute{};
    SUNMatrix matrix{};
    SUNLinearSolver solver{};
    void* memory{};

    // The serial vectors borrow the data in y and atol until this owner is destroyed.
    ~Native() {
        if (memory) CVodeFree(&memory);
        if (solver) SUNLinSolFree(solver);
        if (matrix) SUNMatDestroy(matrix);
        if (absolute) N_VDestroy(absolute);
        if (state) N_VDestroy(state);
        if (context) SUNContext_Free(&context);
    }

    // Use CVODE's own dense difference quotients and specify the reference settings locally.
    void Initialize(Rhs& rhs, VectorXd& y, VectorXd& atol, double rtol, int order) {
        Check(SUNContext_Create(SUN_COMM_NULL, &context));
        state = N_VMake_Serial(rhs.n, y.data(), context);
        absolute = N_VMake_Serial(rhs.n, atol.data(), context);
        matrix = SUNDenseMatrix(rhs.n, rhs.n, context);
        memory = CVodeCreate(CV_BDF, context);
        if (!state || !absolute || !matrix || !memory) throw std::bad_alloc();
        solver = SUNLinSol_Dense(state, matrix, context);
        if (!solver) throw std::bad_alloc();
        Check(CVodeInit(memory, Rhs::Evaluate, 0, state));
        Check(CVodeSetUserData(memory, &rhs));
        Check(CVodeSVtolerances(memory, rtol, absolute));
        Check(CVodeSetLinearSolver(memory, solver, matrix));
        Check(CVodeSetMaxOrd(memory, order));
        Check(CVodeSetLSetupFrequency(memory, 30));
        Check(CVodeSetJacEvalFrequency(memory, 51));
        Check(CVodeSetMaxNumSteps(memory, 1'000'000));
        Check(CVodeSetStabLimDet(memory, SUNFALSE));
    }
};

struct Position {
    MaximumBdfOrder order;
    int segment{}, step{};
    std::size_t call{};

    template <class T>
    void Same(const char* field, T reference, T actual, int component = -1) const {
        if (std::isfinite(reference) && std::memcmp(&reference, &actual, sizeof(T)) == 0) return;
        std::cerr << "BDF" << static_cast<int>(order) << " segment " << segment
                  << " step " << step << " RHS call " << call << " " << field;
        if (component >= 0) std::cerr << "[" << component << "]";
        std::cerr << " native " << std::hexfloat << reference << " ORVD " << actual << '\n';
        throw std::runtime_error("first difference");
    }

    void Counters(void* memory, const ContinuousStateIntegrationStatistics& work) const {
        auto compare = [&](const char* name, auto query, std::uint64_t actual) {
            long expected{};
            Check(query(memory, &expected));
            Same(name, static_cast<std::uint64_t>(expected), actual);
            if (step == 0) Same(name, std::uint64_t{0}, actual);
        };
        compare("steps", CVodeGetNumSteps, work.successful_internal_step_count);
        compare("RHS", CVodeGetNumRhsEvals, work.right_hand_side_evaluation_count);
        compare("DQ", CVodeGetNumLinRhsEvals, work.linear_solver_right_hand_side_evaluation_count);
        compare("error tests", CVodeGetNumErrTestFails, work.error_test_failure_count);
        compare("iterations", CVodeGetNumNonlinSolvIters, work.nonlinear_solver_iteration_count);
        compare("nonlinear failures", CVodeGetNumNonlinSolvConvFails,
                work.nonlinear_solver_convergence_failure_count);
        compare("setups", CVodeGetNumLinSolvSetups, work.linear_solver_setup_count);
        compare("Jacobian", CVodeGetNumJacEvals, work.jacobian_evaluation_count);
    }
};

void Compare(MaximumBdfOrder order, bool jump) {
    const int n = jump ? 1 : 3;
    const double rtol = jump ? 0 : 1e-8;
    VectorXd atol = VectorXd::Constant(n, jump ? 1.0 : 1e-10);
    VectorXd y = VectorXd::Zero(n);
    if (!jump) y[0] = 1;
    VectorXd endpoint = y;
    Rhs native_rhs(n), rhs(n);
    Native native;
    native.Initialize(native_rhs, y, atol, rtol, static_cast<int>(order));
    orvd::integrators::CvodeContinuousStateAdvancer advancer(
        rhs, 0, endpoint, {rtol, atol}, order, orvd::integrators::BdfJacobianIncrementRule::kCvode);
    double time = 0;
    int high_order_total = 0;
    for (int segment = 1; segment <= (jump ? 1 : 2); ++segment) {
        Position at{order, segment};
        if (segment == 2) {
            native_rhs.calls.clear();
            rhs.calls.clear();
            Check(CVodeReInit(native.memory, time, native.state));
            advancer.ReinitializeAfterExternalChange(advancer.current_time_seconds(), endpoint);
            at.Same("native restart calls", std::size_t{0}, native_rhs.calls.size());
            at.Same("adapter restart calls", std::size_t{0}, rhs.calls.size());
            at.Counters(native.memory, advancer.integration_statistics());
        }
        auto work = advancer.integration_statistics();
        double stop = jump ? 1 : 0.5 * segment;
        double first = 0, largest = 0;
        int high_order = 0;
        while (time < stop && (!jump || at.step < 2)) {
            ++at.step;
            const double start = time;
            Check(CVodeSetStopTime(native.memory, stop));
            const int result = CVode(native.memory, stop, native.state, &time, CV_ONE_STEP);
            if (result != CV_TSTOP_RETURN) Check(result);
            const auto step = advancer.AdvanceOneInternalStepToward(stop, endpoint);
            while (at.call < std::min(native_rhs.calls.size(), rhs.calls.size())) {
                const auto& a = native_rhs.calls[at.call];
                const auto& b = rhs.calls[at.call];
                ++at.call;
                at.Same("time", a.time, b.time);
                for (int i = 0; i < n; ++i) at.Same("state", a.state[i], b.state[i], i);
                for (int i = 0; i < n; ++i) at.Same("RHS", a.derivative[i], b.derivative[i], i);
            }
            if (native_rhs.calls.size() != rhs.calls.size()) {
                ++at.call;  // First call present on only one side.
                at.Same("call count", native_rhs.calls.size(), rhs.calls.size());
            }
            at.Same("start", start, step.start_time_seconds);
            at.Same("end", time, step.end_time_seconds);
            at.Same("published time", time, advancer.current_time_seconds());
            at.Same("reached", time == stop, step.reached_stop);
            for (int i = 0; i < n; ++i) at.Same("endpoint", y[i], endpoint[i], i);
            int last{};
            Check(CVodeGetLastOrder(native.memory, &last));
            at.Same("order", last, advancer.last_bdf_order());
            const auto previous = work;
            work = advancer.integration_statistics();
            at.Counters(native.memory, work);
            const auto count = work.right_hand_side_evaluation_count +
                               work.linear_solver_right_hand_side_evaluation_count;
            at.Same("accounted calls", count, static_cast<std::uint64_t>(at.call));
            if (last >= 2 &&
                work.jacobian_evaluation_count == previous.jacobian_evaluation_count + 1 &&
                work.error_test_failure_count == previous.error_test_failure_count &&
                work.nonlinear_solver_convergence_failure_count ==
                    previous.nonlinear_solver_convergence_failure_count) {
                ++high_order;
            }
            if (at.step == 1) first = time - start;
            largest = std::max(largest, time - start);
            if (jump && at.step == 1) {
                at.Same("initial error tests failed", std::uint64_t{0}, work.error_test_failure_count);
                native_rhs.jump_time = rhs.jump_time = time;
                stop = 2 * time;
            }
        }
        high_order_total += high_order;
        std::cout << "BDF" << static_cast<int>(order) << (jump ? " jump " : " oscillator ")
                  << segment << " steps " << at.step << " J " << work.jacobian_evaluation_count
                  << " higher-order J " << high_order << " RHS " << at.call
                  << " error tests failed " << work.error_test_failure_count
                  << " first " << std::hexfloat << first
                  << " max " << largest << '\n';
        if (!work.jacobian_evaluation_count) throw std::runtime_error("no Jacobian");
        if (jump && (at.step != 2 || time >= stop || work.error_test_failure_count != 6 ||
                     work.nonlinear_solver_convergence_failure_count != 0)) {
            throw std::runtime_error("missing six error-test rejections before acceptance");
        }
    }
    if (!jump && !high_order_total) throw std::runtime_error("no higher-order Jacobian");
}
}  // namespace

int main() {
    try {
        for (auto order : {MaximumBdfOrder::kSecond, MaximumBdfOrder::kFifth}) {
            Compare(order, false);
            Compare(order, true);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
