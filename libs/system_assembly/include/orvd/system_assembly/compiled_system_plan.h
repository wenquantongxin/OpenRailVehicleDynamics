#pragma once

/// @file
/// The compiled evaluation order of the first executable system.
///
/// The graph contains one multibody component and its optional force plans.
/// The order established by SystemAssemblyDescription
/// evaluates each present plan once, assembles the resulting body wrenches,
/// and evaluates [qdot; vdot; zdot] once. The
/// component's existing versioned caches and its preallocated forward-dynamics
/// workspace remain the only cache/workspace mechanisms; this plan does not
/// build a second dependency graph.
///
/// Initialization updates, periodic updates and periodic publishes are empty by
/// construction in this first graph.  No generic event, witness, per-step,
/// monitor, forced-event or discrete-update type is exposed.  Timing and commit
/// semantics for the first real event-producing consumer are fixed in
/// ADR-0003; an API appears only when that consumer does.

#include <vector>

#include <Eigen/Dense>

#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::system_assembly {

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

    /// The last and only derivative-producing operation in the current static
    /// order.
    [[nodiscard]] MultibodyComponentIndex derivative_component() const {
        return derivative_component_;
    }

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

    /// All declared joints at the current evaluation point, with the same
    /// applied loads as a derivative evaluation. The parent acts on the child
    /// at the child joint origin, with force and moment expressed in world axes.
    [[nodiscard]] std::vector<multibody_model::JointReaction> CalcJointReactions(
        SystemRuntimeContext& context) const;

   private:
    MultibodyComponentView EvaluateForceSources(SystemRuntimeContext& context) const;

    const SystemInstance* system_;
    MultibodyComponentIndex derivative_component_;
};

}  // namespace orvd::system_assembly
