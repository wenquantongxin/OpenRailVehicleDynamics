#pragma once

// Private, non-installed bridge between the backend-neutral system evaluator
// and CVODE's dense Jacobian callback. No SUNDIALS type crosses this boundary.

#include <cstdint>
#include <exception>

#include <Eigen/Core>

namespace orvd::integrators {

class CvodeContinuousStateAdvancer;

namespace internal {

struct DenseFiniteDifferenceJacobianBatchResult final {
    std::int64_t attempted_right_hand_side_evaluation_count{};
    // Of the baseline, or else of the lowest column that failed.
    std::exception_ptr first_failure;
    // f(t, y) as the provider evaluated it first, where the columns are to be
    // differenced from that and not from the caller's. It is the provider's
    // and holds until its next batch.
    const Eigen::VectorXd* baseline_derivatives{nullptr};
};

class DenseFiniteDifferenceJacobianProvider {
   public:
    virtual ~DenseFiniteDifferenceJacobianProvider() = default;

    [[nodiscard]] virtual int continuous_state_size() const noexcept = 0;
    [[nodiscard]] virtual int requested_worker_count() const noexcept = 0;

    // Evaluates f(t, y + increment[j] e_j) for every state column. The output
    // is preallocated as state_size by state_size, with one derivative vector
    // per column. The differencing arithmetic remains owned by CVODE's adapter
    // so this provider contains no backend formula. So does the baseline
    // derivative, unless the provider evaluates f(t, y) first and returns it:
    // it does where its columns are solved by a method that need not give the
    // adapter's baseline to the last bit.
    // A failed evaluation is returned rather than thrown so the adapter can
    // first account for every RHS evaluation actually attempted by the batch.
    [[nodiscard]] virtual DenseFiniteDifferenceJacobianBatchResult
    CalcPerturbedDerivatives(
        double time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
        const Eigen::Ref<const Eigen::VectorXd>& increments,
        Eigen::MatrixXd& perturbed_derivatives) = 0;

    [[nodiscard]] virtual bool IsRecoverableFailure(
        const std::exception_ptr& failure) const noexcept = 0;
};

// The public CVODE wrapper does not expose a Jacobian-policy constructor.
// SystemContinuousStateAdvancer alone reaches this private registration seam.
class DenseFiniteDifferenceJacobianRegistration final {
   public:
    static void Attach(
        CvodeContinuousStateAdvancer& advancer,
        DenseFiniteDifferenceJacobianProvider& provider);
};

}  // namespace internal
}  // namespace orvd::integrators
