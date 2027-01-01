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

/// The controller has supplied a new hold, possibly with the same torque values.
struct HeldTorqueControlTick final {};

/// The ordered sample times must span the complete accepted-to-target interval.
void RequireValidStateSampleTimes(double accepted_time_seconds, double target_time_seconds,
                                  std::span<const double> sample_times_seconds);

/// The advance stopped near a singular position of the constraints, where it
/// could not reliably go on. Unlike after other failures, what was reached is
/// kept: the accepted context holds the end of the last step.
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
/// Start on the constraints and keep the input angles fixed. All methods
/// close the positions and velocities at each step end. Zhai uses
/// its prescribed step and propagates a failed correction without retrying.
///
/// `system`, `plan` and `accepted_context` are borrowed and must outlive this
/// object. The trial context and configured numerical backend are private.
/// A successful advance commits time and state together. If it fails after
/// entering the backend, synchronize from the accepted context before retrying.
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
    /// entry must equal `target_time_seconds`. On success the first and last
    /// columns hold the starting and target states. Intermediate samples do
    /// not stop the backend. When supplied, on_accepted_step receives each
    /// successful internal endpoint time in seconds.
    ///
    /// Success commits the target state. AdvanceStoppedByConstraints commits
    /// the last endpoint and carries the samples reached. Other failures
    /// preserve the accepted context. As in AdvanceTo, a failure after entering
    /// the backend requires synchronization before the next advance.
    /// A same-time request takes one sample without entering the backend.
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

    /// Copies the live settings, including any scales updated by synchronization.
    [[nodiscard]] EffectiveIntegrationSettings effective_settings() const;

    /// Copies the accepted state, context-local data and step history into
    /// the trial context, then reinitializes the integration method.
    ///
    /// Call this after an external change to the accepted state or context-local
    /// physical parameters, or after a failure once the backend was entered.
    /// The accepted history must correspond to the new state. This overload
    /// always discards any previous Jacobian, even at an identical endpoint.
    void SynchronizeAfterAcceptedContextChange();

    /// Same synchronization for a control tick that only updates held torques.
    /// With BDF2 reuse enabled, an unchanged endpoint and unchanged physical
    /// parameters allow the first Jacobian request to use the preceding tick.
    void SynchronizeAfterAcceptedContextChange(HeldTorqueControlTick);

   private:
    void Synchronize(bool held_torque_tick);
    class Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}  // namespace orvd::integrators
