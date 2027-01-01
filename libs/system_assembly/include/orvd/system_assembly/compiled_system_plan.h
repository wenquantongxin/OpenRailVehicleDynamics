#pragma once

/// @file
/// The compiled evaluation order of the first executable system.
///
/// The graph contains one multibody component and its optional force plans.
/// The order established by SystemAssemblyDescription
/// evaluates each present plan once, assembles the resulting body wrenches,
/// and evaluates [qdot; vdot; zdot] once. What constraints change of vdot comes
/// last, since their forces follow from all others. The component's existing
/// versioned caches and the preallocated workspaces beside it remain the only
/// cache/workspace mechanisms; this plan does not build a second dependency
/// graph.
///
/// Initialization updates, periodic updates and periodic publishes are empty by
/// construction in this first graph.  No generic event, witness, per-step,
/// monitor, forced-event or discrete-update type is exposed.  Timing and commit
/// semantics for the first real event-producing consumer are fixed in
/// ADR-0003; an API appears only when that consumer does.

#include <exception>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::system_assembly {

/// Generalized forces at one evaluation point, in the model's velocity order:
/// N for a translational coordinate, N m for a rotational one.
struct GeneralizedForceBalance {
    /// M(q) a + C(q, v) v for the stated accelerations a, less gravity and
    /// joint damping.
    Eigen::VectorXd required;

    /// What each force source applies. Zero for a source the system lacks.
    Eigen::VectorXd vehicle;
    Eigen::VectorXd wheel_rail;
    Eigen::VectorXd active_torque;
    Eigen::VectorXd tyre_road;
    /// With what the constraints respond to all these, whatever accelerations are stated.
    Eigen::VectorXd constraints;

    /// The generalized force still missing to produce those accelerations.
    [[nodiscard]] Eigen::VectorXd Residual() const {
        return required - vehicle - wheel_rail - active_torque - tyre_road - constraints;
    }
};

class CompiledSystemPlan {
   public:
    /// Compiles `system` once.  The non-movable system must outlive the plan.
    explicit CompiledSystemPlan(const SystemInstance& system);
    CompiledSystemPlan(SystemInstance&&) = delete;
    CompiledSystemPlan(const SystemInstance&&) = delete;

    CompiledSystemPlan(const CompiledSystemPlan&) = delete;
    CompiledSystemPlan& operator=(const CompiledSystemPlan&) = delete;
    CompiledSystemPlan(CompiledSystemPlan&&) = delete;
    CompiledSystemPlan& operator=(CompiledSystemPlan&&) = delete;

    /// First required step strictly between the endpoints on the nanosecond clock.
    [[nodiscard]] std::optional<double> NextRequiredStepTime(
        double current_time_seconds, double target_time_seconds) const;

    /// Select the forward side for derivative evaluations, starting at the
    /// installed endpoint. A trial keeps this selection across step retries.
    void BeginTrialInterval(SystemRuntimeContext& trial) const;

    /// At a reached stop, has the right-hand side changed since the interval began?
    [[nodiscard]] bool ReachedDerivativeJump(const SystemRuntimeContext& trial) const;

    /// The last and only derivative-producing operation in the current static
    /// order.
    [[nodiscard]] MultibodyComponentIndex derivative_component() const {
        return derivative_component_;
    }

    /// Initialize, synchronize or commit a context. Only the step history comes from source.
    /// A rejected transfer leaves the destination's time, state and history unchanged.
    void SetStateWithHistory(SystemRuntimeContext& destination, double time_seconds,
                             const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
                             const SystemRuntimeContext& source) const;

    /// After sampling a successful step, update history at its installed endpoint, all or none.
    /// Returns true if there is history to account for, even when its values are unchanged.
    [[nodiscard]] bool UpdateStepHistory(SystemRuntimeContext& candidate) const;

    /// Before evaluating a perturbed column, reuse exact results from the same evaluation
    /// method. Neither the base nor the destination's step history changes.
    void SeedEvaluationCachesFrom(const SystemRuntimeContext& base,
                                  SystemRuntimeContext& destination) const;

    /// Whether a shorter step may resolve a trial failure. Does not apply to history updates.
    [[nodiscard]] bool IsRecoverableTrialFailure(const std::exception_ptr& failure) const noexcept;

    /// Evaluates the state currently installed in `context` without writing q,
    /// v, z or any context-local input.  Whether that context is
    /// an accepted state or an integrator trial state is decided by its owner;
    /// this operation does not accept a state or commit numerical history.
    /// Logical caches, the model-bound call workspace and the context's own
    /// scratch may be updated and reused.
    ///
    /// There is no call-time applied force. A system's forces come from its
    /// assembled plans. A caller who needs an
    /// arbitrary research or test wrench calls the multibody facade directly
    /// one layer below.
    ///
    /// The caller owns the already-sized output, which is [qdot; vdot; zdot].
    /// Validation and failure atomicity are the multibody facade's existing
    /// contract.
    void CalcStateTimeDerivatives(
        SystemRuntimeContext& context,
        Eigen::VectorXd& state_time_derivatives) const;

    /// The owner and physical quantity of one entry in [qdot; vdot; zdot].
    [[nodiscard]] std::string DescribeStateDerivative(int index) const;

    /// All declared joints at the current evaluation point, with the same
    /// applied loads as a derivative evaluation. The parent acts on the child
    /// at the child joint origin, with force and moment expressed in world axes.
    /// Includes the effort of any coordinate coupling on the joint's own axis.
    /// Multipliers remain in the constraint workspace of `context` for querying
    /// spatial reactions and individual coupling loads.
    /// On a constrained system, supplying multipliers replays those loads in place
    /// of solving for them. This leaves the workspace multipliers unchanged.
    [[nodiscard]] std::vector<multibody_model::JointReaction> CalcJointReactions(
        SystemRuntimeContext& context, const Eigen::VectorXd* multipliers = nullptr) const;

    /// The generalized forces that the stated accelerations require and those
    /// that each force source applies, at the current evaluation point. The
    /// accelerations need not be the ones the system would take: at rest, zero
    /// accelerations make the residual the static imbalance.
    [[nodiscard]] GeneralizedForceBalance CalcGeneralizedForceBalance(
        SystemRuntimeContext& context,
        const Eigen::VectorXd& generalized_velocity_derivatives) const;

    /// The internal states that would not change while the bodies go on moving as in `context`.
    /// Each force source gives its own. Those of `context` are not read.
    [[nodiscard]] Eigen::VectorXd CalcSteadyInternalStates(SystemRuntimeContext& context) const;

    /// The three that follow are all that an integrator needs of the constraints of a system, and
    /// are for a system that has some.
    ///
    /// Establishes the start that later positions are measured against. Throws
    /// std::invalid_argument if the checks of their independence fail there, or
    /// multibody_constraints::ConstraintFailure if a distance has no direction.
    /// CopyContextLocalData shares this start with the other contexts that take derivatives,
    /// correct a step or report loads along this motion.
    void RequireIndependentConstraints(SystemRuntimeContext& context) const;

    /// Brings the state in `context`, which one step from the continuous state `step_start_state`
    /// has reached, back to where the constraints are met.
    ///
    /// Throws multibody_constraints::ConstraintFailure where they cannot be met, or where the step
    /// ends next to a singular position or may have passed one. A shorter step may then do.
    void CorrectStepEnd(const Eigen::Ref<const Eigen::VectorXd>& step_start_state,
                        SystemRuntimeContext& context) const;

    /// Where the state in `context` is near a singular position, names the main equations in the
    /// combination closest to losing independence.
    [[nodiscard]] std::optional<std::string> DescribeSingularPosition(
        SystemRuntimeContext& context) const;

   private:
    MultibodyComponentView EvaluateForceSources(
        SystemRuntimeContext& context,
        std::optional<double> interval_start_seconds = std::nullopt) const;
    // [qdot; vdot] under the force sources last evaluated, into the scratch of the context, and the
    // multipliers of the constraints into their workspace.
    void CalcMultibodyStateTimeDerivatives(SystemRuntimeContext& context,
                                           const MultibodyComponentView& component) const;

    const SystemInstance* system_;
    MultibodyComponentIndex derivative_component_;
};

}  // namespace orvd::system_assembly
