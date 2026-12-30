#pragma once

// Each worker owns its trial context. The source supplies the current step
// history and, unless a separate baseline is supplied, the evaluation caches.

#include <memory>
#include <vector>

#include "derivative_batch.h"
#include "orvd/integrators/system_integration_configuration.h"
#include "orvd/integrators/system_rhs_bridge.h"

namespace orvd::integrators::internal {

class SystemDerivativeBatch final : public DerivativeBatch {
   public:
    // Both sides of each difference must use the same method, so supply a matching
    // baseline context if the worker contexts use a different method from the main RHS.
    SystemDerivativeBatch(
        const system_assembly::SystemInstance& system,
        const system_assembly::CompiledSystemPlan& plan,
        const system_assembly::SystemRuntimeContext& source_context,
        std::vector<std::unique_ptr<system_assembly::SystemRuntimeContext>> contexts,
        std::unique_ptr<system_assembly::SystemRuntimeContext> baseline,
        NoCallTimeAppliedForces no_call_time_applied_forces);
    ~SystemDerivativeBatch() override;

    [[nodiscard]] int point_size() const noexcept override { return state_size_; }
    [[nodiscard]] int requested_worker_count() const noexcept override {
        return static_cast<int>(workers_.size());
    }

    [[nodiscard]] DerivativeBatchResult Evaluate(
        double time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& baseline_state,
        const Eigen::Ref<const Eigen::MatrixXd>& trial_states,
        Eigen::Ref<Eigen::MatrixXd> derivatives) override;

    void SynchronizeContextLocalDataFrom(
        const system_assembly::SystemRuntimeContext& source_context);
    void IncludeWorkerCounts(ContinuousStateIntegrationStatistics& work) const;
    [[nodiscard]] WheelRailContactTimings::ParallelJacobian timings() const;

   private:
    struct Worker;
    const system_assembly::SystemInstance* system_;
    const system_assembly::CompiledSystemPlan* plan_;
    const system_assembly::SystemRuntimeContext* source_context_;
    int state_size_;
    int peak_worker_count_{};
    std::vector<std::unique_ptr<Worker>> workers_;
    std::unique_ptr<Worker> baseline_;
    Eigen::VectorXd baseline_derivatives_;
    std::vector<std::exception_ptr> failures_;
    std::vector<unsigned char> attempted_;
    double timed_columns_wall_seconds_{0.0};
};

}  // namespace orvd::integrators::internal
