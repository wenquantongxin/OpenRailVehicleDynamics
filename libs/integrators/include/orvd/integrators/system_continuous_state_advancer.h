#pragma once

/// @file
/// Accepted/trial transaction boundary for continuous system advancement.

#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <Eigen/Dense>

#include "orvd/integrators/continuous_state_advancer.h"
#include "orvd/integrators/system_rhs_bridge.h"
#include "orvd/integrators/system_integration_configuration.h"

namespace orvd::system_assembly {
class CompiledSystemPlan;
class SystemInstance;
class SystemRuntimeContext;
}  // namespace orvd::system_assembly

namespace orvd::integrators {

/// The ordered sample times must span the complete accepted-to-target interval.
void RequireValidStateSampleTimes(double accepted_time_seconds, double target_time_seconds,
                                  std::span<const double> sample_times_seconds);

/// The advance ended next to a singular position of the constraints, such as the
/// dead point of a linkage, where the system could go on in more than one way.
/// Unlike after other failures, what was reached is kept: the accepted context
/// holds the end of the last step.
class AdvanceStoppedByConstraints final : public std::runtime_error {
   public:
    AdvanceStoppedByConstraints(const std::string& reason, Eigen::MatrixXd samples)
        : std::runtime_error(reason), state_samples(std::move(samples)) {}
    /// Where samples were asked for, one column for each time up to the
    /// accepted one.
    Eigen::MatrixXd state_samples;
};

/// Advances one compiled system while keeping trial state out of its accepted
/// runtime context.
///
/// A system with constraints has to start where they are met and independent,
/// and to keep its input angles. CVODE brings the end of every step back to
/// where the constraints are met; the other methods do not yet, and are
/// refused.
///
/// `system`, `plan` and `accepted_context` are borrowed and must outlive this
/// object. The dedicated RHS context and numerical backend are private. The
/// configuration explicitly selects one of the supported methods. A
/// successful public advance accepts time and the complete continuous state
/// exactly once; a failed advance requires explicit synchronization from the
/// still-valid accepted context before another attempt.
class SystemContinuousStateAdvancer final {
   public:
    SystemContinuousStateAdvancer(
        const system_assembly::SystemInstance& system,
        const system_assembly::CompiledSystemPlan& plan,
        system_assembly::SystemRuntimeContext& accepted_context,
        SystemIntegrationConfiguration configuration,
        NoCallTimeAppliedForces);
    ~SystemContinuousStateAdvancer();

    SystemContinuousStateAdvancer(
        system_assembly::SystemInstance&&,
        const system_assembly::CompiledSystemPlan&,
        system_assembly::SystemRuntimeContext&,
        SystemIntegrationConfiguration, NoCallTimeAppliedForces) = delete;
    SystemContinuousStateAdvancer(
        const system_assembly::SystemInstance&&,
        const system_assembly::CompiledSystemPlan&,
        system_assembly::SystemRuntimeContext&,
        SystemIntegrationConfiguration, NoCallTimeAppliedForces) = delete;
    SystemContinuousStateAdvancer(
        const system_assembly::SystemInstance&,
        system_assembly::CompiledSystemPlan&&,
        system_assembly::SystemRuntimeContext&,
        SystemIntegrationConfiguration, NoCallTimeAppliedForces) = delete;
    SystemContinuousStateAdvancer(
        const system_assembly::SystemInstance&,
        const system_assembly::CompiledSystemPlan&&,
        system_assembly::SystemRuntimeContext&,
        SystemIntegrationConfiguration, NoCallTimeAppliedForces) = delete;

    SystemContinuousStateAdvancer(const SystemContinuousStateAdvancer&) =
        delete;
    SystemContinuousStateAdvancer& operator=(
        const SystemContinuousStateAdvancer&) = delete;
    SystemContinuousStateAdvancer(SystemContinuousStateAdvancer&&) = delete;
    SystemContinuousStateAdvancer& operator=(SystemContinuousStateAdvancer&&) =
        delete;

    /// Advances to a finite time no earlier than the accepted time.
    ///
    /// A same-time request is a no-op.  Any failure after entering the backend
    /// blocks another advance until `SynchronizeAfterAcceptedContextChange()`
    /// succeeds, and all but AdvanceStoppedByConstraints leave the accepted
    /// context unchanged. The configured
    /// maximum_internal_steps_per_advance bounds successful internal steps;
    /// exhaustion is reported as kAdvanceWorkBudgetExhausted.
    void AdvanceTo(double target_time_seconds);

    /// Advances once while returning selected states from the successful
    /// internal-step dense intervals.
    ///
    /// `sample_times_seconds` must be non-empty, finite and strictly
    /// increasing. Its first entry must equal the accepted time and its last
    /// entry must equal `target_time_seconds`. The first and last columns equal
    /// the entry and accepted endpoint states, respectively. Intermediate
    /// sample times do not become numerical-backend stops. When supplied,
    /// on_accepted_step receives each successful internal endpoint time in seconds.
    /// The public context is committed only after the whole advance succeeds.
    ///
    /// The returned matrix and the accepted endpoint are one transaction. Any
    /// failure after entering the backend returns no matrix and requires
    /// explicit synchronization, and all but AdvanceStoppedByConstraints leave
    /// the accepted context unchanged. A
    /// same-time request is admitted only as one sample and does not enter the
    /// backend.
    [[nodiscard]] Eigen::MatrixXd AdvanceToWithDenseStateSamples(
        double target_time_seconds,
        std::span<const double> sample_times_seconds,
        const std::function<void(double)>& on_accepted_step = {});

    /// Returns cumulative backend work without entering the RHS hot path.
    /// The counters restart after a successful explicit synchronization,
    /// because synchronization reinitializes the numerical backend.
    [[nodiscard]] ContinuousStateIntegrationStatistics
    integration_statistics() const;

    /// What the advances so far measured of the wheel-rail contact, where the
    /// configuration asked for it. Construction and synchronization are not
    /// timed, and a failed advance counts for the time it took.
    [[nodiscard]] std::optional<WheelRailContactTimings> wheel_rail_contact_timings() const;

    /// The identity of the concrete configured runtime.
    [[nodiscard]] std::string_view method_identifier() const noexcept;

    /// Copies the accepted state, admitted context-local data and latest
    /// wheel-rail projection branches into the trial/backend configuration,
    /// then reinitializes numerical history.
    ///
    /// Call this after an external accepted-state or admitted context-local
    /// physical-parameter change, and after a failed advance. A caller that
    /// relocates a vehicle to an unrelated track branch must construct a newly
    /// resolved start-up context rather than asking this local history to find
    /// a global root. It is deliberately explicit and is not part of the RHS
    /// hot path.
    void SynchronizeAfterAcceptedContextChange();

   private:
    class Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}  // namespace orvd::integrators
