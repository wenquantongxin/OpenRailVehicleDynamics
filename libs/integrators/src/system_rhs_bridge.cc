#include "orvd/integrators/system_rhs_bridge.h"

#include <cmath>
#include <format>
#include <stdexcept>

#include "jacobian_evaluation.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/system_assembly/compiled_system_plan.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::integrators {

SystemRhsBridge::SystemRhsBridge(
    const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan,
    system_assembly::SystemRuntimeContext& trial_context,
    NoCallTimeAppliedForces)
    : system_(&system),
      plan_(&plan),
      trial_context_(&trial_context),
      derivative_buffer_(system.continuous_state_size()) {
    // Resolving the component once validates that the trial context belongs to
    // this system and that the plan was compiled from the same system.  The
    // returned view is deliberately not retained.
    (void)system_->GetMultibodyComponentView(
        *trial_context_, plan_->derivative_component());
}

SystemRhsBridge::~SystemRhsBridge() = default;

int SystemRhsBridge::continuous_state_size() const {
    return system_->continuous_state_size();
}

void SystemRhsBridge::SynchronizeContextLocalDataFrom(
    const system_assembly::SystemRuntimeContext& source_context) {
    system_->CopyContextLocalData(source_context, *trial_context_);
}

void SystemRhsBridge::CalcTimeDerivatives(
    double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
    Eigen::Ref<Eigen::VectorXd> state_time_derivatives) {
    if (continuous_state.size() != continuous_state_size()) {
        throw std::invalid_argument(
            "system RHS bridge: trial state has the wrong size; nothing was "
            "written");
    }
    if (state_time_derivatives.size() != continuous_state_size()) {
        throw std::invalid_argument(
            "system RHS bridge: derivative output has the wrong size; nothing "
            "was written");
    }

    system_->SetTimeAndContinuousState(*trial_context_, time_seconds,
                                       continuous_state);
    plan_->CalcStateTimeDerivatives(*trial_context_, derivative_buffer_);
    for (int i = 0; i < derivative_buffer_.size(); ++i) {
        const double value = derivative_buffer_[i];
        if (!std::isfinite(value)) {
            throw ContinuousStateNumericalFailure(
                ContinuousStateNumericalFailure::Reason::kNonFiniteRightHandSide, 0,
                std::format("non-finite system derivative at t={} s, Jacobian={}, derivative[{}], {}={}",
                            time_seconds, internal::JacobianEvaluation::active() ? "yes" : "no", i,
                            plan_->DescribeStateDerivative(i),
                            std::isnan(value) ? "NaN" : value > 0 ? "+inf" : "-inf"));
        }
    }
    state_time_derivatives = derivative_buffer_;
}

bool SystemRhsBridge::corrects_step_ends() const { return system_->constraints() != nullptr; }

void SystemRhsBridge::CalcStepEndCorrection(
    const Eigen::Ref<const Eigen::VectorXd>& step_start_state,
    double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
    Eigen::Ref<Eigen::VectorXd> correction) {
    system_->SetTimeAndContinuousState(*trial_context_, time_seconds, continuous_state);
    plan_->CorrectStepEnd(step_start_state, *trial_context_);
    system_->CopyContinuousState(*trial_context_, correction);
    correction -= continuous_state;
}

bool SystemRhsBridge::IsRecoverableFailure(
    const std::exception_ptr& failure) const noexcept {
    return plan_->IsRecoverableTrialFailure(failure);
}

}  // namespace orvd::integrators
