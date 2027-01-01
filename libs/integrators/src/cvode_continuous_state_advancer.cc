#include "cvode_continuous_state_advancer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include <cvode/cvode.h>
#include <cvode/cvode_ls.h>
#include <cvode/cvode_proj.h>
#include <nvector/nvector_serial.h>
#include <sundials/sundials_context.h>
#include <sundials/sundials_types.h>
#include <sundials/sundials_version.h>
#include <sunlinsol/sunlinsol_dense.h>
#include <sunmatrix/sunmatrix_dense.h>

#include "derivative_batch.h"
#include "integrator_limits.h"

namespace orvd::integrators {
namespace {

static_assert(std::is_same_v<sunrealtype, double>);
static_assert(std::is_same_v<sunindextype, std::int32_t>);

constexpr long int kJacobianEvaluationFrequency = 51;
constexpr long int kLinearSetupFrequency = 30;
constexpr bool kStabilityLimitDetection = false;
constexpr bool kProjectErrorEstimate = false;
constexpr double kShortestStepSeconds = 1e-12;

std::optional<std::string> SundialsVersion() {
    int major, minor, patch;
    char label[sizeof(SUNDIALS_VERSION)];
    if (SUNDIALSGetVersionNumber(&major, &minor, &patch, label, sizeof(label)) != 0)
        return std::nullopt;
    return std::to_string(major) + "." + std::to_string(minor) + "." + std::to_string(patch);
}

int RequireSupportedMaximumBdfOrder(internal::MaximumBdfOrder order) {
    switch (order) {
        case internal::MaximumBdfOrder::kSecond:
        case internal::MaximumBdfOrder::kFifth:
            return internal::MaximumBdfOrderValue(order);
    }
    throw std::invalid_argument(
        "CVODE continuous-state advancer: unsupported maximum BDF order");
}

[[noreturn]] void ThrowSundialsFailure(const char* operation, int flag) {
    throw std::runtime_error(
        std::string("CVODE continuous-state advancer: ") + operation +
        " failed with SUNDIALS flag " + std::to_string(flag));
}

[[noreturn]] void ThrowCvodeAdvanceFailure(int flag) {
    using Reason = ContinuousStateNumericalFailure::Reason;
    Reason reason;
    switch (flag) {
        case CV_TOO_MUCH_WORK:
            reason = Reason::kAdvanceWorkBudgetExhausted;
            break;
        case CV_TOO_MUCH_ACC:
            reason = Reason::kRequestedAccuracyUnattainable;
            break;
        case CV_ERR_FAILURE:
            reason = Reason::kRepeatedErrorTestFailure;
            break;
        case CV_CONV_FAILURE:
            reason = Reason::kRepeatedNonlinearConvergenceFailure;
            break;
        default:
            ThrowSundialsFailure("CVode", flag);
    }
    throw ContinuousStateNumericalFailure(
        reason, flag,
        "CVODE continuous-state advancer: CVode failed with SUNDIALS flag " +
            std::to_string(flag));
}

void RequireCvodeSuccess(int flag, const char* operation) {
    if (flag != CV_SUCCESS) {
        ThrowSundialsFailure(operation, flag);
    }
}

std::uint64_t RequireNonnegativeCount(long int value, const char* name) {
    if (value < 0) {
        throw std::runtime_error(
            std::string("CVODE continuous-state advancer: ") + name +
            " returned a negative counter");
    }
    return static_cast<std::uint64_t>(value);
}

struct CvodeResources final {
    SUNContext context{nullptr};
    void* memory{nullptr};
    N_Vector state{nullptr};
    N_Vector absolute_tolerances{nullptr};
    N_Vector dense_state{nullptr};
    SUNMatrix matrix{nullptr};
    SUNLinearSolver linear_solver{nullptr};

    CvodeResources() = default;
    CvodeResources(const CvodeResources&) = delete;
    CvodeResources& operator=(const CvodeResources&) = delete;

    ~CvodeResources() {
        if (memory != nullptr) {
            CVodeFree(&memory);
        }
        if (linear_solver != nullptr) {
            SUNLinSolFree(linear_solver);
        }
        if (matrix != nullptr) {
            SUNMatDestroy(matrix);
        }
        if (absolute_tolerances != nullptr) {
            N_VDestroy(absolute_tolerances);
        }
        if (dense_state != nullptr) {
            N_VDestroy(dense_state);
        }
        if (state != nullptr) {
            N_VDestroy(state);
        }
        if (context != nullptr) {
            SUNContext_Free(&context);
        }
    }
};

void CopyEigenToNVector(const Eigen::Ref<const Eigen::VectorXd>& source,
                        N_Vector destination) {
    std::copy_n(source.data(), source.size(),
                N_VGetArrayPointer(destination));
}

void CopyNVectorToEigen(N_Vector source,
                        Eigen::Ref<Eigen::VectorXd> destination) {
    std::copy_n(N_VGetArrayPointer(source), destination.size(),
                destination.data());
}

}  // namespace

class CvodeContinuousStateAdvancer::Implementation final {
   public:
    Implementation(ContinuousStateRhs& rhs,
                   double initial_time_seconds,
                   Eigen::VectorXd initial_continuous_state,
                   ContinuousStateErrorTolerances tolerances,
                   internal::MaximumBdfOrder maximum_bdf_order,
                   BdfJacobianIncrementRule increment_rule,
                   int maximum_jacobian_reuse_control_ticks)
        : rhs_(&rhs),
          state_size_(rhs.continuous_state_size()),
          maximum_bdf_order_(
              RequireSupportedMaximumBdfOrder(maximum_bdf_order)),
          relative_tolerance_(tolerances.relative_tolerance()),
          calc_increments_(increment_rule == BdfJacobianIncrementRule::kCvode
                               ? CalcCvodeIncrements
                               : CalcToleranceRatioIncrements),
          public_time_seconds_(initial_time_seconds),
          public_state_(std::move(initial_continuous_state)),
          serial_batch_(rhs, public_state_.size()) {
        ValidateConstruction(tolerances);
        if (maximum_jacobian_reuse_control_ticks != 0) {
            if (maximum_bdf_order_ != 2 || maximum_jacobian_reuse_control_ticks != 1) {
                throw std::invalid_argument(
                    "maximum_jacobian_reuse_control_ticks must be 0 or 1 for BDF2 and 0 for BDF5");
            }
            saved_jacobian_.resize(state_size_, state_size_);
        }
        InitializeResources(tolerances);
    }

    [[nodiscard]] int state_size() const { return state_size_; }
    [[nodiscard]] int maximum_bdf_order() const {
        return maximum_bdf_order_;
    }
    [[nodiscard]] int last_bdf_order() const {
        int order{};
        RequireCvodeSuccess(CVodeGetLastOrder(resources_.memory, &order),
                            "CVodeGetLastOrder");
        return order;
    }
    [[nodiscard]] double public_time_seconds() const {
        return public_time_seconds_;
    }

    [[nodiscard]] EffectiveBdfSettings Settings() const {
        return {maximum_bdf_order_,
                calc_increments_ == CalcCvodeIncrements ? BdfJacobianIncrementRule::kCvode
                                                        : BdfJacobianIncrementRule::kToleranceRatio,
                relative_tolerance_,
                Eigen::Map<const Eigen::VectorXd>(
                    N_VGetArrayPointer(resources_.absolute_tolerances), state_size_),
                kLinearSetupFrequency, kJacobianEvaluationFrequency,
                internal::kMaximumInternalStepsPerPublicAdvance, kStabilityLimitDetection,
                projection_, SundialsVersion(), saved_jacobian_.size() != 0 ? 1 : 0};
    }

    [[nodiscard]] ContinuousStateIntegrationStatistics Statistics() const {
        long int steps{};
        long int rhs_evaluations{};
        long int error_test_failures{};
        long int nonlinear_iterations{};
        long int nonlinear_convergence_failures{};
        long int linear_solver_setups{};
        long int jacobian_evaluations{};
        RequireCvodeSuccess(CVodeGetNumSteps(resources_.memory, &steps),
                            "CVodeGetNumSteps");
        RequireCvodeSuccess(
            CVodeGetNumRhsEvals(resources_.memory, &rhs_evaluations),
            "CVodeGetNumRhsEvals");
        RequireCvodeSuccess(
            CVodeGetNumErrTestFails(resources_.memory, &error_test_failures),
            "CVodeGetNumErrTestFails");
        RequireCvodeSuccess(
            CVodeGetNumNonlinSolvIters(resources_.memory,
                                      &nonlinear_iterations),
            "CVodeGetNumNonlinSolvIters");
        RequireCvodeSuccess(
            CVodeGetNumNonlinSolvConvFails(
                resources_.memory, &nonlinear_convergence_failures),
            "CVodeGetNumNonlinSolvConvFails");
        RequireCvodeSuccess(
            CVodeGetNumLinSolvSetups(resources_.memory,
                                    &linear_solver_setups),
            "CVodeGetNumLinSolvSetups");
        RequireCvodeSuccess(
            CVodeGetNumJacEvals(resources_.memory, &jacobian_evaluations),
            "CVodeGetNumJacEvals");
        ContinuousStateIntegrationStatistics work{
            RequireNonnegativeCount(steps, "CVodeGetNumSteps"),
            RequireNonnegativeCount(rhs_evaluations,
                                    "CVodeGetNumRhsEvals"),
            jacobian_rhs_evaluations_,
            RequireNonnegativeCount(error_test_failures,
                                    "CVodeGetNumErrTestFails"),
            RequireNonnegativeCount(nonlinear_iterations,
                                    "CVodeGetNumNonlinSolvIters"),
            RequireNonnegativeCount(
                nonlinear_convergence_failures,
                "CVodeGetNumNonlinSolvConvFails"),
            RequireNonnegativeCount(linear_solver_setups,
                                    "CVodeGetNumLinSolvSetups"),
            RequireNonnegativeCount(jacobian_evaluations,
                                    "CVodeGetNumJacEvals"),
            derivative_batch_->requested_worker_count()};
        work.previous_tick_jacobian_reuse_count = previous_tick_jacobian_reuse_count_;
        return work;
    }

    void AttachDerivativeBatch(internal::DerivativeBatch& batch) {
        if (derivative_batch_ != &serial_batch_) {
            throw std::logic_error(
                "CVODE continuous-state advancer: a derivative batch "
                "is already attached");
        }
        if (batch.point_size() != state_size_ ||
            batch.requested_worker_count() < 1) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: the derivative batch point size "
                "differs from the state size or the requested worker count is not positive");
        }
        derivative_batch_ = &batch;
    }

    void CopyPublicState(Eigen::Ref<Eigen::VectorXd> output) const {
        if (output.size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: current-state output has "
                "the wrong size; nothing was written");
        }
        output = public_state_;
    }

    [[nodiscard]] ContinuousStateInternalStep AdvanceOneInternalStepToward(
        double stop_time_seconds,
        Eigen::Ref<Eigen::VectorXd> endpoint_continuous_state) {
        if (!std::isfinite(stop_time_seconds)) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: stop time must be finite");
        }
        if (stop_time_seconds < public_time_seconds_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: stop time precedes the "
                "current successful endpoint");
        }
        if (endpoint_continuous_state.size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: endpoint output has the "
                "wrong size; nothing was written");
        }
        if (needs_reinitialization_) {
            throw std::logic_error(
                "CVODE continuous-state advancer: a prior backend failure "
                "requires reinitialization before advancing");
        }
        if (stop_time_seconds == public_time_seconds_) {
            endpoint_continuous_state = public_state_;
            return ContinuousStateInternalStep{
                public_time_seconds_, public_time_seconds_, true};
        }

        const double step_begin_time_seconds = public_time_seconds_;
        dense_interval_.reset();
        backend_exception_ = nullptr;
        const int stop_flag =
            CVodeSetStopTime(resources_.memory, stop_time_seconds);
        if (stop_flag != CV_SUCCESS) {
            MarkBackendFailure();
            ThrowSundialsFailure("CVodeSetStopTime", stop_flag);
        }

        sunrealtype reached_time{};
        const int advance_flag = CVode(resources_.memory, stop_time_seconds,
                                       resources_.state, &reached_time,
                                       CV_ONE_STEP);
        if (advance_flag != CV_SUCCESS && advance_flag != CV_TSTOP_RETURN) {
            const std::exception_ptr exception = backend_exception_;
            MarkBackendFailure();
            if (exception != nullptr) {
                std::rethrow_exception(exception);
            }
            ThrowCvodeAdvanceFailure(advance_flag);
        }
        // A recoverable RHS refusal may have preceded this successful step.
        // Do not let that rejected trial escape after CVODE has reduced its
        // step and found an admissible endpoint.
        backend_exception_ = nullptr;
        sunrealtype backend_time{};
        sunrealtype last_step{};
        const int time_flag =
            CVodeGetCurrentTime(resources_.memory, &backend_time);
        if (time_flag != CV_SUCCESS) {
            MarkBackendFailure();
            ThrowSundialsFailure("CVodeGetCurrentTime", time_flag);
        }
        const int step_flag = CVodeGetLastStep(resources_.memory, &last_step);
        if (step_flag != CV_SUCCESS) {
            MarkBackendFailure();
            ThrowSundialsFailure("CVodeGetLastStep", step_flag);
        }
        if (!std::isfinite(backend_time) || !std::isfinite(last_step) ||
            backend_time != reached_time ||
            !(backend_time > step_begin_time_seconds) ||
            backend_time > stop_time_seconds || last_step <= 0.0) {
            MarkBackendFailure();
            throw std::runtime_error(
                "CVODE continuous-state advancer: invalid successful-step "
                "metadata for dense output");
        }

        public_state_ = Eigen::Map<const Eigen::VectorXd>(
            N_VGetArrayPointer(resources_.state), state_size_);
        public_time_seconds_ = backend_time;
        endpoint_continuous_state = public_state_;
        dense_interval_ = ContinuousStateDenseOutputInterval{
            step_begin_time_seconds, backend_time};
        return ContinuousStateInternalStep{
            step_begin_time_seconds, backend_time,
            backend_time == stop_time_seconds};
    }

    [[nodiscard]] bool has_fresh_jacobian() const {
        return jacobian_source_ == JacobianSource::kCurrentTick;
    }

    void Reinitialize(
        double committed_time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& committed_continuous_state,
        bool held_torque_tick) {
        // Borrowing a matrix never renews it. Only a fresh evaluation in
        // the tick just completed can supply the next tick's first request.
        const bool carry = held_torque_tick && has_fresh_jacobian();
        jacobian_source_ = JacobianSource::kNone;
        if (!std::isfinite(committed_time_seconds)) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: committed time must be "
                "finite");
        }
        if (committed_continuous_state.size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: committed state has the "
                "wrong size");
        }
        if (!committed_continuous_state.allFinite()) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: committed state must be "
                "finite");
        }

        dense_interval_.reset();
        backend_exception_ = nullptr;
        CopyEigenToNVector(committed_continuous_state, resources_.state);
        const int flag = CVodeReInit(resources_.memory, committed_time_seconds,
                                     resources_.state);
        if (flag != CV_SUCCESS) {
            MarkBackendFailure();
            ThrowSundialsFailure("CVodeReInit", flag);
        }

        public_state_ = committed_continuous_state;
        public_time_seconds_ = committed_time_seconds;
        jacobian_rhs_evaluations_ = 0;
        previous_tick_jacobian_reuse_count_ = 0;
        if (carry) jacobian_source_ = JacobianSource::kPreviousTick;
        needs_reinitialization_ = false;
    }

    [[nodiscard]] std::optional<ContinuousStateDenseOutputInterval>
    dense_interval() const {
        return dense_interval_;
    }

    void CopyDenseState(double time_seconds,
                        Eigen::Ref<Eigen::VectorXd> output) const {
        if (!std::isfinite(time_seconds)) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: dense-output time must be "
                "finite");
        }
        if (output.size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: dense-state output has the "
                "wrong size; nothing was written");
        }
        if (!dense_interval_.has_value()) {
            throw std::logic_error(
                "CVODE continuous-state advancer: dense output is unavailable");
        }
        if (time_seconds < dense_interval_->start_time_seconds ||
            time_seconds > dense_interval_->end_time_seconds) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: requested time is outside "
                "the current dense-output interval");
        }

        const int flag = CVodeGetDky(resources_.memory, time_seconds, 0,
                                     resources_.dense_state);
        if (flag != CV_SUCCESS) {
            ThrowSundialsFailure("CVodeGetDky", flag);
        }
        CopyNVectorToEigen(resources_.dense_state, output);
    }

   private:
    static int EvaluateRhs(sunrealtype time_seconds, N_Vector state,
                           N_Vector state_time_derivatives,
                           void* user_data) noexcept {
        auto& self = *static_cast<Implementation*>(user_data);
        try {
            const Eigen::Map<const Eigen::VectorXd> input(
                N_VGetArrayPointer(state), self.state_size_);
            Eigen::Map<Eigen::VectorXd> output(
                N_VGetArrayPointer(state_time_derivatives), self.state_size_);
            self.rhs_->CalcTimeDerivatives(time_seconds, input, output);
            self.backend_exception_ = nullptr;
            return 0;
        } catch (...) {
            self.backend_exception_ = std::current_exception();
            return self.rhs_->IsRecoverableFailure(self.backend_exception_)
                       ? 1
                       : -1;
        }
    }

    static int CorrectStepEnd(sunrealtype time_seconds, N_Vector state,
                              N_Vector correction, sunrealtype, N_Vector,
                              void* user_data) noexcept {
        auto& self = *static_cast<Implementation*>(user_data);
        try {
            const Eigen::Map<const Eigen::VectorXd> input(
                N_VGetArrayPointer(state), self.state_size_);
            Eigen::Map<Eigen::VectorXd> output(
                N_VGetArrayPointer(correction), self.state_size_);
            // Every try of one step starts at the end that was returned last.
            self.rhs_->CalcStepEndCorrection(self.public_state_, time_seconds, input, output);
            self.backend_exception_ = nullptr;
            return 0;
        } catch (...) {
            self.backend_exception_ = std::current_exception();
            return self.rhs_->IsRecoverableFailure(self.backend_exception_)
                       ? 1
                       : -1;
        }
    }

    static void CalcCvodeIncrements(Implementation& self, double time_seconds,
                                    N_Vector state, N_Vector state_derivatives,
                                    N_Vector error_weights) {
        constexpr double kMinimumDifferenceIncrementMultiplier = 1000.0;
        RequireCvodeSuccess(
            CVodeGetErrWeights(self.resources_.memory, error_weights),
            "CVodeGetErrWeights");
        sunrealtype nonlinear_system_time_seconds{};
        N_Vector predicted_state{nullptr};
        N_Vector current_state{nullptr};
        N_Vector current_state_derivatives{nullptr};
        sunrealtype gamma{};
        sunrealtype inverse_method_coefficient{};
        N_Vector scaled_correction{nullptr};
        void* nonlinear_system_user_data{nullptr};
        RequireCvodeSuccess(
            CVodeGetNonlinearSystemData(
                self.resources_.memory, &nonlinear_system_time_seconds,
                &predicted_state, &current_state,
                &current_state_derivatives, &gamma,
                &inverse_method_coefficient, &scaled_correction,
                &nonlinear_system_user_data),
            "CVodeGetNonlinearSystemData");
        if (inverse_method_coefficient == 0.0) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: the nonlinear-system "
                "method coefficient is zero while constructing a dense "
                "Jacobian");
        }

        // SUNDIALS' built-in dense finite-difference Jacobian uses the
        // active internal step cv_h. gamma = cv_h * rl1 normally recovers
        // it by division. If the product has adjacent floating-point
        // preimages, the current-step query retains the original value
        // while that value remains consistent with this trial endpoint.
        double current_step_seconds =
            gamma / inverse_method_coefficient;
        sunrealtype proposed_step_seconds{};
        RequireCvodeSuccess(
            CVodeGetCurrentStep(self.resources_.memory,
                                &proposed_step_seconds),
            "CVodeGetCurrentStep");
        if (proposed_step_seconds * inverse_method_coefficient == gamma &&
            self.public_time_seconds_ + proposed_step_seconds ==
                time_seconds) {
            current_step_seconds = proposed_step_seconds;
        }

        const double derivative_norm =
            N_VWrmsNorm(state_derivatives, error_weights);
        const double minimum_increment =
            derivative_norm != 0.0
                ? kMinimumDifferenceIncrementMultiplier *
                      std::abs(current_step_seconds) * SUN_UNIT_ROUNDOFF *
                      static_cast<double>(self.state_size_) *
                      derivative_norm
                : 1.0;
        const double square_root_roundoff =
            std::sqrt(SUN_UNIT_ROUNDOFF);
        const double* const state_data = N_VGetArrayPointer(state);
        const double* const error_weight_data =
            N_VGetArrayPointer(error_weights);
        for (int column = 0; column < self.state_size_; ++column) {
            self.jacobian_increments_[column] = std::max(
                square_root_roundoff * std::abs(state_data[column]),
                minimum_increment / error_weight_data[column]);
        }
    }

    // With fixed absolute tolerances, lowering a positive relative tolerance raises the floor.
    static void CalcToleranceRatioIncrements(Implementation& self, double,
                                             N_Vector state, N_Vector, N_Vector) {
        const Eigen::Map<const Eigen::ArrayXd> values(
            N_VGetArrayPointer(state), self.state_size_);
        const Eigen::Map<const Eigen::ArrayXd> absolute(
            N_VGetArrayPointer(self.resources_.absolute_tolerances), self.state_size_);
        const double square_root_roundoff = std::sqrt(SUN_UNIT_ROUNDOFF);
        if (self.relative_tolerance_ > 0.0) {
            self.jacobian_increments_.array() =
                square_root_roundoff * values.abs().max(absolute / self.relative_tolerance_);
        } else {
            self.jacobian_increments_.array() =
                (square_root_roundoff * values.abs()).max(absolute);
        }
    }

    static int EvaluateDenseJacobian(
        sunrealtype time_seconds, N_Vector state, N_Vector state_derivatives,
        SUNMatrix jacobian, void* user_data, N_Vector error_weights,
        N_Vector, N_Vector) noexcept {
        auto& self = *static_cast<Implementation*>(user_data);
        try {
            if (jacobian == nullptr ||
                SUNMatGetID(jacobian) != SUNMATRIX_DENSE ||
                SM_ROWS_D(jacobian) != self.state_size_ ||
                SM_COLUMNS_D(jacobian) != self.state_size_) {
                throw std::logic_error(
                    "CVODE continuous-state advancer: the dense "
                    "Jacobian callback received incompatible storage");
            }

            if (self.jacobian_source_ == JacobianSource::kPreviousTick) {
                self.jacobian_source_ = JacobianSource::kNone;
                std::copy_n(self.saved_jacobian_.data(), self.saved_jacobian_.size(),
                            SUNDenseMatrix_Data(jacobian));
                ++self.previous_tick_jacobian_reuse_count_;
                self.backend_exception_ = nullptr;
                return 0;
            }
            self.calc_increments_(self, time_seconds, state, state_derivatives, error_weights);
            const Eigen::Map<const Eigen::VectorXd> state_view(
                N_VGetArrayPointer(state), self.state_size_);
            for (int column = 0; column < self.state_size_; ++column) {
                self.trial_states_.col(column) = state_view;
                self.trial_states_(column, column) += self.jacobian_increments_[column];
            }
            const auto batch = self.derivative_batch_->Evaluate(
                time_seconds, state_view, self.trial_states_, self.perturbed_derivatives_);
            if (batch.attempted_right_hand_side_evaluation_count < 0) {
                throw std::runtime_error(
                    "CVODE continuous-state advancer: the derivative batch "
                    "reported a negative count of RHS evaluations");
            }
            self.jacobian_rhs_evaluations_ +=
                static_cast<std::uint64_t>(
                    batch.attempted_right_hand_side_evaluation_count);
            if (batch.baseline_failure) std::rethrow_exception(batch.baseline_failure);
            for (const auto& failure : batch.failures) {
                if (failure) std::rethrow_exception(failure);
            }
            // A separate baseline adds one RHS evaluation to the derivative batch.
            const bool own_baseline = batch.baseline_derivatives != nullptr;
            if (batch.attempted_right_hand_side_evaluation_count !=
                self.state_size_ + (own_baseline ? 1 : 0)) {
                throw std::runtime_error(
                    "CVODE continuous-state advancer: the derivative batch must count "
                    "one RHS evaluation per state column and one for a separate baseline, if any");
            }

            const double* const baseline_derivative_data =
                own_baseline ? batch.baseline_derivatives->data()
                             : N_VGetArrayPointer(state_derivatives);
            for (int column = 0; column < self.state_size_; ++column) {
                double* const output_column =
                    SUNDenseMatrix_Column(jacobian, column);
                const double inverse_increment =
                    1.0 / self.jacobian_increments_[column];
                for (int row = 0; row < self.state_size_; ++row) {
                    output_column[row] =
                        inverse_increment *
                        (self.perturbed_derivatives_(row, column) -
                         baseline_derivative_data[row]);
                }
            }
            // CVODE will overwrite J with I - gamma J and factor it in place.
            if (self.saved_jacobian_.size() != 0) {
                self.saved_jacobian_ = Eigen::Map<const Eigen::MatrixXd>(
                    SUNDenseMatrix_Data(jacobian), self.state_size_, self.state_size_);
                self.jacobian_source_ = self.saved_jacobian_.allFinite()
                    ? JacobianSource::kCurrentTick : JacobianSource::kNone;
            }
            self.backend_exception_ = nullptr;
            return 0;
        } catch (...) {
            self.backend_exception_ = std::current_exception();
            return self.rhs_->IsRecoverableFailure(self.backend_exception_) ? 1 : -1;
        }
    }

    void ValidateConstruction(
        const ContinuousStateErrorTolerances& tolerances) const {
        if (state_size_ <= 0) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: RHS state size must be "
                "positive");
        }
        if (!std::isfinite(public_time_seconds_)) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: initial time must be finite");
        }
        if (public_state_.size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: initial state size does not "
                "match the RHS");
        }
        if (!public_state_.allFinite()) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: initial state must be "
                "finite");
        }
        if (tolerances.component_absolute_tolerances().size() != state_size_) {
            throw std::invalid_argument(
                "CVODE continuous-state advancer: absolute-tolerance size "
                "does not match the RHS");
        }
    }

    void InitializeResources(
        const ContinuousStateErrorTolerances& tolerances) {
        const int context_flag =
            SUNContext_Create(SUN_COMM_NULL, &resources_.context);
        if (context_flag != 0) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: SUNContext_Create failed "
                "with flag " + std::to_string(context_flag));
        }
        resources_.state =
            N_VNew_Serial(static_cast<sunindextype>(state_size_),
                          resources_.context);
        resources_.absolute_tolerances =
            N_VNew_Serial(static_cast<sunindextype>(state_size_),
                          resources_.context);
        resources_.dense_state =
            N_VNew_Serial(static_cast<sunindextype>(state_size_),
                          resources_.context);
        if (resources_.state == nullptr ||
            resources_.absolute_tolerances == nullptr ||
            resources_.dense_state == nullptr) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: N_VNew_Serial failed");
        }
        CopyEigenToNVector(public_state_, resources_.state);
        CopyEigenToNVector(tolerances.component_absolute_tolerances(),
                           resources_.absolute_tolerances);

        resources_.memory = CVodeCreate(CV_BDF, resources_.context);
        if (resources_.memory == nullptr) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: CVodeCreate failed");
        }
        RequireCvodeSuccess(
            CVodeInit(resources_.memory, &Implementation::EvaluateRhs,
                      public_time_seconds_, resources_.state),
            "CVodeInit");
        RequireCvodeSuccess(CVodeSetUserData(resources_.memory, this),
                            "CVodeSetUserData");
        RequireCvodeSuccess(
            CVodeSVtolerances(resources_.memory, tolerances.relative_tolerance(),
                              resources_.absolute_tolerances),
            "CVodeSVtolerances");

        resources_.matrix = SUNDenseMatrix(
            static_cast<sunindextype>(state_size_),
            static_cast<sunindextype>(state_size_), resources_.context);
        if (resources_.matrix == nullptr) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: dense matrix allocation "
                "failed");
        }
        resources_.linear_solver = SUNLinSol_Dense(
            resources_.state, resources_.matrix, resources_.context);
        if (resources_.linear_solver == nullptr) {
            throw std::runtime_error(
                "CVODE continuous-state advancer: dense linear solver "
                "allocation failed");
        }
        RequireCvodeSuccess(
            CVodeSetLinearSolver(resources_.memory, resources_.linear_solver,
                                 resources_.matrix),
            "CVodeSetLinearSolver");
        jacobian_increments_.resize(state_size_);
        trial_states_.resize(state_size_, state_size_);
        perturbed_derivatives_.resize(state_size_, state_size_);
        RequireCvodeSuccess(
            CVodeSetJacFn(resources_.memory,
                          &Implementation::EvaluateDenseJacobian),
            "CVodeSetJacFn");
        RequireCvodeSuccess(
            CVodeSetMaxOrd(resources_.memory, maximum_bdf_order_),
            "CVodeSetMaxOrd");
        RequireCvodeSuccess(
            CVodeSetLSetupFrequency(resources_.memory, kLinearSetupFrequency),
            "CVodeSetLSetupFrequency");
        RequireCvodeSuccess(
            CVodeSetJacEvalFrequency(resources_.memory,
                                     kJacobianEvaluationFrequency),
            "CVodeSetJacEvalFrequency");
        RequireCvodeSuccess(
            CVodeSetMaxNumSteps(resources_.memory,
                               static_cast<long int>(
                                   internal::
                                       kMaximumInternalStepsPerPublicAdvance)),
            "CVodeSetMaxNumSteps");
        RequireCvodeSuccess(
            CVodeSetStabLimDet(resources_.memory, kStabilityLimitDetection),
            "CVodeSetStabLimDet");
        if (rhs_->corrects_step_ends()) {
            // Every step is corrected: a correction now and then would leave
            // jumps in the history. The error estimate is left as it is. CVODE
            // could correct it too, but would then compare it with estimates
            // for other orders that are not, and stay at low orders.
            RequireCvodeSuccess(
                CVodeSetProjFn(resources_.memory, &Implementation::CorrectStepEnd),
                "CVodeSetProjFn");
            RequireCvodeSuccess(CVodeSetProjErrEst(resources_.memory, kProjectErrorEstimate),
                                "CVodeSetProjErrEst");
            // Where the end of no step can be corrected, steps would shrink to
            // the rounding of the time and go on one by one.
            RequireCvodeSuccess(
                CVodeSetMinStep(resources_.memory, kShortestStepSeconds),
                "CVodeSetMinStep");
            projection_ = {kProjectErrorEstimate, kShortestStepSeconds};
        }
    }

    void MarkBackendFailure() {
        dense_interval_.reset();
        jacobian_source_ = JacobianSource::kNone;
        needs_reinitialization_ = true;
    }

    ContinuousStateRhs* rhs_;
    int state_size_;
    const int maximum_bdf_order_;
    const double relative_tolerance_;
    decltype(&CalcCvodeIncrements) const calc_increments_;
    double public_time_seconds_;
    Eigen::VectorXd public_state_;
    CvodeResources resources_;
    std::optional<EffectiveBdfSettings::Projection> projection_;
    internal::SerialDerivativeBatch serial_batch_;
    internal::DerivativeBatch* derivative_batch_{&serial_batch_};
    Eigen::VectorXd jacobian_increments_;
    Eigen::MatrixXd trial_states_;
    Eigen::MatrixXd perturbed_derivatives_;
    std::uint64_t jacobian_rhs_evaluations_{0};
    enum class JacobianSource { kNone, kCurrentTick, kPreviousTick };
    Eigen::MatrixXd saved_jacobian_;
    JacobianSource jacobian_source_{JacobianSource::kNone};
    std::uint64_t previous_tick_jacobian_reuse_count_{0};
    std::optional<ContinuousStateDenseOutputInterval> dense_interval_;
    std::exception_ptr backend_exception_;
    bool needs_reinitialization_{false};
};

CvodeContinuousStateAdvancer::CvodeContinuousStateAdvancer(
    ContinuousStateRhs& rhs,
    double initial_time_seconds,
    Eigen::VectorXd initial_continuous_state,
    ContinuousStateErrorTolerances tolerances,
    internal::MaximumBdfOrder maximum_bdf_order,
    BdfJacobianIncrementRule increment_rule,
    int maximum_jacobian_reuse_control_ticks)
    : implementation_(std::make_unique<Implementation>(
          rhs, initial_time_seconds, std::move(initial_continuous_state),
          std::move(tolerances), maximum_bdf_order, increment_rule,
          maximum_jacobian_reuse_control_ticks)) {}

CvodeContinuousStateAdvancer::~CvodeContinuousStateAdvancer() = default;

int CvodeContinuousStateAdvancer::configured_maximum_bdf_order() const {
    return implementation_->maximum_bdf_order();
}

int CvodeContinuousStateAdvancer::last_bdf_order() const {
    return implementation_->last_bdf_order();
}

void internal::DenseFiniteDifferenceJacobianRegistration::Attach(
    CvodeContinuousStateAdvancer& advancer,
    DerivativeBatch& batch) {
    advancer.implementation_->AttachDerivativeBatch(batch);
}

int CvodeContinuousStateAdvancer::continuous_state_size() const {
    return implementation_->state_size();
}

double CvodeContinuousStateAdvancer::current_time_seconds() const {
    return implementation_->public_time_seconds();
}

ContinuousStateIntegrationStatistics
CvodeContinuousStateAdvancer::integration_statistics() const {
    return implementation_->Statistics();
}

EffectiveBdfSettings CvodeContinuousStateAdvancer::effective_settings() const {
    return implementation_->Settings();
}

void CvodeContinuousStateAdvancer::CopyCurrentState(
    Eigen::Ref<Eigen::VectorXd> continuous_state) const {
    implementation_->CopyPublicState(continuous_state);
}

ContinuousStateInternalStep
CvodeContinuousStateAdvancer::AdvanceOneInternalStepToward(
    double stop_time_seconds,
    Eigen::Ref<Eigen::VectorXd> endpoint_continuous_state) {
    return implementation_->AdvanceOneInternalStepToward(
        stop_time_seconds, endpoint_continuous_state);
}

void CvodeContinuousStateAdvancer::ReinitializeAfterExternalChange(
    double committed_time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& committed_continuous_state) {
    implementation_->Reinitialize(committed_time_seconds,
                                  committed_continuous_state, false);
}

bool CvodeContinuousStateAdvancer::has_fresh_jacobian() const {
    return implementation_->has_fresh_jacobian();
}

void CvodeContinuousStateAdvancer::ReinitializeForHeldTorqueTick(
    double time_seconds, const Eigen::Ref<const Eigen::VectorXd>& state) {
    implementation_->Reinitialize(time_seconds, state, true);
}

std::optional<ContinuousStateDenseOutputInterval>
CvodeContinuousStateAdvancer::dense_output_interval() const {
    return implementation_->dense_interval();
}

void CvodeContinuousStateAdvancer::CopyDenseState(
    double time_seconds,
    Eigen::Ref<Eigen::VectorXd> continuous_state) const {
    implementation_->CopyDenseState(time_seconds, continuous_state);
}

}  // namespace orvd::integrators
