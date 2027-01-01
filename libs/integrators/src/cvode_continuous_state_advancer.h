#pragma once

/// @file
/// The SUNDIALS CVODE implementation of the continuous-state advancer.

#include <memory>

#include <Eigen/Dense>

#include "orvd/integrators/continuous_state_advancer.h"
#include "orvd/integrators/system_integration_configuration.h"

namespace orvd::integrators {

namespace internal {
class DerivativeBatch;
class DenseFiniteDifferenceJacobianRegistration;
enum class MaximumBdfOrder : int { kSecond = 2, kFifth = 5 };
[[nodiscard]] constexpr int MaximumBdfOrderValue(MaximumBdfOrder order) noexcept {
    return static_cast<int>(order);
}
}

/// Advances one positive-dimensional continuous state with SUNDIALS CVODE.
///
/// Source-private BDF backend with an explicitly selected maximum order.
/// Uses double precision, a serial vector, and a dense finite-difference
/// Jacobian. `rhs` is borrowed and must outlive this object. SUNDIALS types and
/// storage do not enter the public interface.
class CvodeContinuousStateAdvancer final : public ContinuousStateAdvancer {
   public:
    CvodeContinuousStateAdvancer(
        ContinuousStateRhs& rhs,
        double initial_time_seconds,
        Eigen::VectorXd initial_continuous_state,
        ContinuousStateErrorTolerances tolerances,
        internal::MaximumBdfOrder maximum_bdf_order,
        BdfJacobianIncrementRule increment_rule = BdfJacobianIncrementRule::kCvode,
        int maximum_jacobian_reuse_control_ticks = 0);
    ~CvodeContinuousStateAdvancer() override;

    CvodeContinuousStateAdvancer(const CvodeContinuousStateAdvancer&) = delete;
    CvodeContinuousStateAdvancer& operator=(
        const CvodeContinuousStateAdvancer&) = delete;
    CvodeContinuousStateAdvancer(CvodeContinuousStateAdvancer&&) = delete;
    CvodeContinuousStateAdvancer& operator=(
        CvodeContinuousStateAdvancer&&) = delete;

    [[nodiscard]] EffectiveBdfSettings effective_settings() const;
    [[nodiscard]] int continuous_state_size() const override;
    [[nodiscard]] double current_time_seconds() const override;
    [[nodiscard]] ContinuousStateIntegrationStatistics
    integration_statistics() const override;
    void CopyCurrentState(
        Eigen::Ref<Eigen::VectorXd> continuous_state) const override;
    [[nodiscard]] ContinuousStateInternalStep AdvanceOneInternalStepToward(
        double stop_time_seconds,
        Eigen::Ref<Eigen::VectorXd> endpoint_continuous_state) override;
    void ReinitializeAfterExternalChange(
        double committed_time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& committed_continuous_state)
        override;
    [[nodiscard]] bool has_fresh_jacobian() const;
    void ReinitializeForHeldTorqueTick(
        double time_seconds, const Eigen::Ref<const Eigen::VectorXd>& state);
    [[nodiscard]] std::optional<ContinuousStateDenseOutputInterval>
    dense_output_interval() const override;
    void CopyDenseState(
        double time_seconds,
        Eigen::Ref<Eigen::VectorXd> continuous_state) const override;

    [[nodiscard]] int configured_maximum_bdf_order() const;
    [[nodiscard]] int last_bdf_order() const;

   private:
    friend class internal::DenseFiniteDifferenceJacobianRegistration;

    class Implementation;
    std::unique_ptr<Implementation> implementation_;
};

class internal::DenseFiniteDifferenceJacobianRegistration final {
   public:
    static void Attach(CvodeContinuousStateAdvancer& advancer, DerivativeBatch& batch);
};

}  // namespace orvd::integrators
