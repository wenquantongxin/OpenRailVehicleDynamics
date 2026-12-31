#include "newmark_core.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <expected>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "coordinate_core_state.h"
#include "derivative_batch.h"
#include "jacobian_evaluation.h"

namespace orvd::integrators::internal {
namespace {

void ValidateScale(const Eigen::VectorXd& scale, int size, const char* name) {
    if (scale.size() != size || !scale.allFinite() ||
        (scale.array() <= 0.0).any()) {
        throw std::invalid_argument(std::string("Newmark: invalid ") + name);
    }
}

NewmarkCoreConfiguration ValidateConfiguration(
    CoordinateSecondOrderProblem& problem, NewmarkCoreConfiguration configuration) {
    const int nq = problem.coordinate_size();
    const int nz = problem.internal_state_size();
    if (nq <= 0 || nz < 0 || nq > std::numeric_limits<int>::max() - nz) {
        throw std::invalid_argument("Newmark: invalid problem dimensions");
    }
    if (!std::isfinite(configuration.step_size_seconds) ||
        configuration.step_size_seconds <= 0.0) {
        throw std::invalid_argument("Newmark: invalid nominal step size");
    }
    const auto& solver = configuration.nonlinear_solver;
    if (solver.maximum_iterations <= 0) {
        throw std::invalid_argument("Newmark: iteration limit must be positive");
    }
    ValidateScale(solver.position_correction_scales, nq, "position scales");
    ValidateScale(solver.velocity_correction_scales, nq, "velocity scales");
    ValidateScale(solver.internal_state_correction_scales, nz,
                  "internal correction scales");
    ValidateScale(solver.acceleration_residual_scales, nq,
                  "acceleration residual scales");
    ValidateScale(solver.internal_state_residual_scales, nz,
                  "internal residual scales");
    ValidateScale(solver.unknown_reference_scales, nq + nz,
                  "unknown reference scales");
    return configuration;
}

double ScaledMaximum(const Eigen::VectorXd& value,
                     const Eigen::VectorXd& scales) {
    double norm = 0.0;
    for (Eigen::Index i = 0; i < value.size(); ++i) {
        norm = std::max(norm, std::abs(value[i]) / scales[i]);
    }
    return norm;
}

// Positive forward difference where representable; at the largest finite
// value use the adjacent finite value on the other side instead of infinity.
double PerturbedValue(double value, double reference) {
    const double nominal = std::sqrt(std::numeric_limits<double>::epsilon()) *
                           std::max(std::abs(value), reference);
    double perturbed = value + nominal;
    if (!std::isfinite(perturbed)) {
        perturbed = std::nextafter(value, -std::numeric_limits<double>::infinity());
    } else if (perturbed == value) {
        perturbed = std::nextafter(value, std::numeric_limits<double>::infinity());
    }
    const double increment = perturbed - value;
    if (!std::isfinite(perturbed) || !std::isfinite(increment) ||
        increment == 0.0) {
        throw CoordinateIntegrationFailure(
            CoordinateIntegrationFailure::Reason::kNonFiniteLinearSystem,
            "Newmark: no finite representable Jacobian perturbation");
    }
    return perturbed;
}

}  // namespace

class NewmarkCore::Implementation final {
   public:
    Implementation(CoordinateSecondOrderProblem& problem,
                   NewmarkCoreConfiguration configuration,
                   const CoordinateState& initial)
        : configuration_(ValidateConfiguration(problem, std::move(configuration))),
          batch_(problem.derivative_batch()),
          state_(problem, configuration_.step_size_seconds, initial,
                 batch_ ? batch_->requested_worker_count() : 1),
          unknown_(state_.nq_ + state_.nz_),
          perturbed_unknown_(unknown_.size()),
          residual_(unknown_.size()),
          perturbed_residual_(unknown_.size()),
          residual_scales_(unknown_.size()),
          correction_(unknown_.size()),
          scaled_right_hand_side_(unknown_.size()),
          scaled_correction_(unknown_.size()),
          jacobian_(unknown_.size(), unknown_.size()),
          scaled_jacobian_(unknown_.size(), unknown_.size()),
          factorization_(unknown_.size(), unknown_.size()),
          perturbed_state_(initial),
          perturbed_b_(state_.nq_),
          perturbed_g_(state_.nz_) {
        if (batch_) {
            perturbed_values_.resize(unknown_.size());
            trial_states_.resize(batch_->point_size(), unknown_.size());
            derivatives_.resize(batch_->point_size(), unknown_.size());
        }
        residual_scales_.head(state_.nq_) =
            configuration_.nonlinear_solver.acceleration_residual_scales;
        residual_scales_.tail(state_.nz_) =
            configuration_.nonlinear_solver.internal_state_residual_scales;
    }

    void Reinitialize(const CoordinateState& initial, NewmarkCoreConfiguration configuration) {
        auto prepared = ValidateConfiguration(state_.problem_, std::move(configuration));
        if (prepared.step_size_seconds != configuration_.step_size_seconds) {
            throw std::invalid_argument("Newmark: reinitialization cannot change the nominal step size");
        }
        // Allocate and validate before invoking any callback. The assignments
        // after successful state initialization use only already owned storage.
        Eigen::VectorXd prepared_residual_scales(residual_scales_.size());
        prepared_residual_scales.head(state_.nq_) =
            prepared.nonlinear_solver.acceleration_residual_scales;
        prepared_residual_scales.tail(state_.nz_) =
            prepared.nonlinear_solver.internal_state_residual_scales;
        state_.Reinitialize(initial);
        configuration_ = std::move(prepared);
        residual_scales_.swap(prepared_residual_scales);
    }

    StepAttempt Advance(double h, std::optional<double> endpoint = std::nullopt) {
        state_.ValidateStepSize(h);
        if (endpoint.has_value()) state_.ValidateExplicitEndpoint(h, *endpoint);
        try {
            const double end = endpoint.has_value() ? *endpoint : state_.StepEnd(h);
            if (!Solve(h, end)) return StepResult::kIterationLimit;
            if (state_.ProjectCandidate()) {
                state_.Evaluate(state_.candidate_, state_.candidate_b_,
                                state_.candidate_g_, false);
            }
            state_.CommitCandidate();
            return StepResult::kAccepted;
        } catch (...) {
            const auto failure = std::current_exception();
            if (state_.problem_.IsRecoverableFailure(failure)) {
                return std::unexpected(failure);
            }
            state_.requires_reinitialization_ = true;
            throw;
        }
    }

    void ComposeEndpoint(const Eigen::VectorXd& unknown, double h, double end,
                         CoordinateState& trial) const {
        const auto& accepted = state_.accepted_;
        trial.time_seconds = end;
        trial.q = accepted.q + h * accepted.s +
                  (0.25 * h * h) * (state_.b_ + unknown.head(state_.nq_));
        trial.s = accepted.s +
                  (0.5 * h) * (state_.b_ + unknown.head(state_.nq_));
        trial.z = unknown.tail(state_.nz_);
    }

    void CalcResidual(const Eigen::VectorXd& unknown, double h,
                      const Eigen::Ref<const Eigen::VectorXd>& b,
                      const Eigen::Ref<const Eigen::VectorXd>& g,
                      Eigen::VectorXd& residual) {
        const auto& accepted = state_.accepted_;
        residual.head(state_.nq_) = unknown.head(state_.nq_) - b;
        residual.tail(state_.nz_) =
            unknown.tail(state_.nz_) - accepted.z - (0.5 * h) * (state_.g_ + g);
        if (!residual.allFinite()) {
            Fail(CoordinateIntegrationFailure::Reason::kNonFiniteLinearSystem,
                 "Newmark: non-finite endpoint residual");
        }
    }

    void EvaluateEndpoint(double h, double end) {
        ComposeEndpoint(unknown_, h, end, state_.candidate_);
        state_.Evaluate(state_.candidate_, state_.candidate_b_, state_.candidate_g_, false);
        CalcResidual(unknown_, h, state_.candidate_b_, state_.candidate_g_, residual_);
    }

    void ComposeColumn(Eigen::Index j, double h, double end) {
        perturbed_unknown_ = unknown_;
        perturbed_unknown_[j] = PerturbedValue(
            unknown_[j], configuration_.nonlinear_solver.unknown_reference_scales[j]);
        ComposeEndpoint(perturbed_unknown_, h, end, perturbed_state_);
    }

    void FillColumn(Eigen::Index j, double h, const Eigen::Ref<const Eigen::VectorXd>& b,
                    const Eigen::Ref<const Eigen::VectorXd>& g) {
        const double increment = perturbed_unknown_[j] - unknown_[j];
        CalcResidual(perturbed_unknown_, h, b, g, perturbed_residual_);
        jacobian_.col(j) = (perturbed_residual_ - residual_) / increment;
    }

    void CalcJacobian(double h, double end) {
        if (!batch_) {
            const JacobianEvaluation evaluation;
            for (Eigen::Index j = 0; j < unknown_.size(); ++j) {
                ComposeColumn(j, h, end);
                state_.Evaluate(perturbed_state_, perturbed_b_, perturbed_g_, true);
                FillColumn(j, h, perturbed_b_, perturbed_g_);
            }
            return;
        }

        const int nq = state_.nq_;
        const int nz = state_.nz_;
        for (Eigen::Index j = 0; j < unknown_.size(); ++j) {
            ComposeColumn(j, h, end);
            state_.CheckTrial(perturbed_state_);
            perturbed_values_[j] = perturbed_unknown_[j];
            auto point = trial_states_.col(j);
            point.head(nq) = perturbed_state_.q;
            point.segment(nq, nq) = perturbed_state_.s;
            point.tail(nz) = perturbed_state_.z;
            auto output = derivatives_.col(j);
            state_.PrepareOutputs(output.segment(nq, nq), output.tail(nz));
        }
        const auto result = batch_->Evaluate(end, Eigen::VectorXd{}, trial_states_, derivatives_);
        state_.statistics_.linear_solver_right_hand_side_evaluation_count +=
            result.attempted_right_hand_side_evaluation_count;

        // A residual may fail before a later column's evaluation error.
        perturbed_unknown_ = unknown_;
        for (Eigen::Index j = 0; j < unknown_.size(); ++j) {
            const auto& failure = result.failures[static_cast<std::size_t>(j)];
            if (failure) std::rethrow_exception(failure);
            const auto b = derivatives_.col(j).segment(nq, nq);
            const auto g = derivatives_.col(j).tail(nz);
            state_.CheckOutputs(b, g);
            perturbed_unknown_[j] = perturbed_values_[j];
            FillColumn(j, h, b, g);
            perturbed_unknown_[j] = unknown_[j];
        }
    }

    [[noreturn]] void Fail(CoordinateIntegrationFailure::Reason reason,
                          const char* message) {
        ++state_.statistics_.nonlinear_solver_convergence_failure_count;
        throw CoordinateIntegrationFailure(reason, message);
    }

    [[nodiscard]] double CorrectionNorm(double h) const {
        const auto& solver = configuration_.nonlinear_solver;
        double norm = 0.0;
        for (int i = 0; i < state_.nq_; ++i) {
            norm = std::max(norm, std::abs((0.25 * h * h) * correction_[i]) /
                                      solver.position_correction_scales[i]);
            norm = std::max(norm, std::abs((0.5 * h) * correction_[i]) /
                                      solver.velocity_correction_scales[i]);
        }
        for (int i = 0; i < state_.nz_; ++i) {
            norm = std::max(norm, std::abs(correction_[state_.nq_ + i]) /
                                      solver.internal_state_correction_scales[i]);
        }
        return norm;
    }

    bool Solve(double h, double end) {
        const auto& solver = configuration_.nonlinear_solver;
        unknown_.head(state_.nq_) = state_.b_;
        unknown_.tail(state_.nz_) = state_.accepted_.z + h * state_.g_;
        EvaluateEndpoint(h, end);
        // The unchanged initial guess has zero correction.
        if (ScaledMaximum(residual_, residual_scales_) <= 1.0) {
            return true;
        }

        for (int iteration = 0; iteration < solver.maximum_iterations;
             ++iteration) {
            ++state_.statistics_.nonlinear_solver_iteration_count;
            ++state_.statistics_.jacobian_evaluation_count;
            CalcJacobian(h, end);
            for (Eigen::Index i = 0; i < unknown_.size(); ++i) {
                scaled_right_hand_side_[i] = -residual_[i] / residual_scales_[i];
                for (Eigen::Index j = 0; j < unknown_.size(); ++j) {
                    scaled_jacobian_(i, j) =
                        (jacobian_(i, j) / residual_scales_[i]) *
                        solver.unknown_reference_scales[j];
                }
            }
            if (!scaled_jacobian_.allFinite() ||
                !scaled_right_hand_side_.allFinite()) {
                Fail(CoordinateIntegrationFailure::Reason::kNonFiniteLinearSystem,
                     "Newmark: non-finite scaled Newton system");
            }
            ++state_.statistics_.linear_solver_setup_count;
            factorization_.compute(scaled_jacobian_);
            if (!factorization_.matrixLU().allFinite()) {
                Fail(CoordinateIntegrationFailure::Reason::kNonFiniteLinearSystem,
                     "Newmark: non-finite Newton factorization");
            }
            if (!factorization_.isInvertible()) {
                Fail(CoordinateIntegrationFailure::Reason::kSingularJacobian,
                     "Newmark: singular endpoint Jacobian");
            }
            scaled_correction_ = factorization_.solve(scaled_right_hand_side_);
            correction_ = scaled_correction_.cwiseProduct(
                solver.unknown_reference_scales);
            if (!correction_.allFinite()) {
                Fail(CoordinateIntegrationFailure::Reason::kNonFiniteLinearSystem,
                     "Newmark: non-finite Newton correction");
            }
            unknown_ += correction_;
            EvaluateEndpoint(h, end);
            if (ScaledMaximum(residual_, residual_scales_) <= 1.0 &&
                CorrectionNorm(h) <= 1.0) {
                return true;
            }
        }
        ++state_.statistics_.nonlinear_solver_convergence_failure_count;
        return false;
    }

    NewmarkCoreConfiguration configuration_;
    DerivativeBatch* batch_;
    CoordinateCoreState state_;
    Eigen::VectorXd unknown_;
    Eigen::VectorXd perturbed_unknown_;
    Eigen::VectorXd residual_;
    Eigen::VectorXd perturbed_residual_;
    Eigen::VectorXd residual_scales_;
    Eigen::VectorXd correction_;
    Eigen::VectorXd scaled_right_hand_side_;
    Eigen::VectorXd scaled_correction_;
    Eigen::MatrixXd jacobian_;
    Eigen::MatrixXd scaled_jacobian_;
    Eigen::FullPivLU<Eigen::MatrixXd> factorization_;
    CoordinateState perturbed_state_;
    Eigen::VectorXd perturbed_b_;
    Eigen::VectorXd perturbed_g_;
    Eigen::VectorXd perturbed_values_;
    Eigen::MatrixXd trial_states_;
    Eigen::MatrixXd derivatives_;
};

NewmarkCore::NewmarkCore(CoordinateSecondOrderProblem& problem,
                         NewmarkCoreConfiguration configuration,
                         const CoordinateState& initial_state)
    : implementation_(std::make_unique<Implementation>(
          problem, std::move(configuration), initial_state)) {}

NewmarkCore::~NewmarkCore() = default;

double NewmarkCore::current_time_seconds() const {
    return implementation_->state_.accepted_.time_seconds;
}

ContinuousStateIntegrationStatistics NewmarkCore::integration_statistics() const {
    return implementation_->state_.statistics_;
}

CoordinateIntegrationDiagnostics NewmarkCore::diagnostics() const {
    return implementation_->state_.diagnostics_;
}

void NewmarkCore::CopyCurrentState(Eigen::Ref<Eigen::VectorXd> q,
                                  Eigen::Ref<Eigen::VectorXd> s,
                                  Eigen::Ref<Eigen::VectorXd> z) const {
    implementation_->state_.CopyCurrentState(q, s, z);
}

NewmarkCore::StepAttempt NewmarkCore::AdvanceOneStep() {
    return implementation_->Advance(implementation_->configuration_.step_size_seconds);
}

NewmarkCore::StepAttempt NewmarkCore::AdvanceOneStep(double step_size_seconds) {
    return implementation_->Advance(step_size_seconds);
}

NewmarkCore::StepAttempt NewmarkCore::AdvanceOneStep(double step_size_seconds,
                                                    double endpoint_time_seconds) {
    return implementation_->Advance(step_size_seconds, endpoint_time_seconds);
}

void NewmarkCore::Reinitialize(const CoordinateState& initial_state) {
    implementation_->state_.Reinitialize(initial_state);
}

void NewmarkCore::Reinitialize(const CoordinateState& initial_state,
                              NewmarkCoreConfiguration configuration) {
    implementation_->Reinitialize(initial_state, std::move(configuration));
}

const NewmarkCoreConfiguration& NewmarkCore::configuration() const {
    return implementation_->configuration_;
}

}  // namespace orvd::integrators::internal
