#pragma once

/// @file
/// Continuous state, held inputs and workspaces for one system evaluation context.

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include <Eigen/Dense>

#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/system_assembly/system_assembly_description.h"

namespace orvd::multibody_constraints {
class ConstraintWorkspace;
class MultibodyConstraints;
}

namespace orvd::multibody_model {
class ForwardDynamicsWorkspace;
class MultibodyEvaluationContext;
class MultibodyModel;
}

namespace orvd::forces {
class WheelRailContactForceWorkspace;
}

namespace orvd::system_assembly {

class CompiledSystemPlan;
class SystemInstance;

namespace internal {
using SystemIdentity = std::uint64_t;
}

/// One angle per model angle parameter and one torque per declared couple,
/// each in its own declaration order, held until the next input event.
struct HeldInputs {
    Eigen::VectorXd angles_radians;
    Eigen::VectorXd torques_newton_metres;
};

/// Each supplied group replaces all of its channels. Omitted groups keep their values.
struct HeldInputUpdate {
    std::optional<std::span<const double>> angles_radians{};
    std::optional<std::span<const double>> torques_newton_metres{};
};

/// The root runtime context for one `SystemInstance`.
///
/// It owns the current time, one multibody evaluation context, the
/// force-element state that belongs to no body, and all admitted context-local
/// data including the held inputs. Its owner decides whether a particular
/// instance is the publicly accepted context or an integrator trial context.
/// The multibody context in turn owns the G21 state store; this class does not
/// mirror q or v. The model-bound forward-dynamics workspace and the scratch
/// the plan needs to reach that facade are created beside it once and reused,
/// so that two contexts of one system can be evaluated without sharing a
/// buffer.
class SystemRuntimeContext {
   public:
    ~SystemRuntimeContext();

    SystemRuntimeContext(const SystemRuntimeContext&) = delete;
    SystemRuntimeContext& operator=(const SystemRuntimeContext&) = delete;
    SystemRuntimeContext(SystemRuntimeContext&&) = delete;
    SystemRuntimeContext& operator=(SystemRuntimeContext&&) = delete;

    [[nodiscard]] const Eigen::VectorXd& generalized_positions() const;
    [[nodiscard]] const Eigen::VectorXd& generalized_velocities() const;

    /// Each series element's reference-end force in newtons, along its
    /// declared axis or its current endpoint line according to its family.
    [[nodiscard]] auto series_spring_damper_forces() const {
        const auto slice = internal_state_layout_.series_force;
        return internal_state_.segment(slice.start, slice.size);
    }

    /// Relaxed lateral force on each wheel along its leftward tyre axis, in newtons.
    [[nodiscard]] auto tyre_lateral_forces() const {
        const auto slice = internal_state_layout_.tyre_lateral_force;
        return internal_state_.segment(slice.start, slice.size);
    }

    /// The nominal forces elements are preloaded with, in the order and the
    /// directions VehicleForcePlan::CalcAppliedForces takes them.  Zero until an
    /// initial state states them.
    [[nodiscard]] const Eigen::VectorXd& nominal_forces() const {
        return nominal_forces_;
    }

    /// Where the rail profile datum of each wheel-rail interface lies along
    /// +z_T, in the contact plan's interface order. Empty without a contact
    /// plan. Zero until a start-up initialisation calibrates them.
    [[nodiscard]] std::span<const double> nominal_rail_offsets_meters() const {
        return nominal_rail_offsets_meters_;
    }

    [[nodiscard]] const HeldInputs& held_inputs() const { return held_inputs_; }

    [[nodiscard]] double time_seconds() const { return time_seconds_; }

    /// A derivative worker evaluates the same side as the unperturbed trial.
    /// This is not step history and is never committed to an accepted context.
    void CopyTrialIntervalFrom(const SystemRuntimeContext& trial) {
        trial_interval_start_seconds_ = trial.trial_interval_start_seconds_;
    }

    /// The local projection branch currently held by this context for each
    /// unique wheel-rail carrier. It is accepted history in a public context
    /// and candidate history in the integrator's trial context. Empty when this
    /// system has no contact force plan. The values are numerical history, not
    /// continuous physical state.
    [[nodiscard]] std::span<const double>
    wheel_rail_projection_station_hints_meters() const;

    /// Set before constructing the advancer. Without a project, use the OpenMP environment.
    void SetCoreCount(std::optional<std::uint64_t> core_count);
    /// The project's request limited to the logical cores available at the start of the run.
    [[nodiscard]] std::optional<std::uint64_t> core_count() const { return core_count_; }
    [[nodiscard]] int peak_contact_worker_count() const;

    /// Whether SystemInstance::TimeWheelRailContact has this context's
    /// wheel-rail contact evaluations timed.
    [[nodiscard]] bool wheel_rail_contact_is_timed() const {
        return wheel_rail_contact_is_timed_;
    }

    /// What this context's wheel-rail contact evaluations took while they were
    /// timed: wall-clock seconds from entry to return or failure, on the
    /// thread that evaluated. It measures this context alone and is never
    /// copied to another.
    [[nodiscard]] double timed_wheel_rail_contact_seconds() const {
        return timed_wheel_rail_contact_seconds_;
    }

   private:
    friend class SystemInstance;
    friend class CompiledSystemPlan;
    SystemRuntimeContext(internal::SystemIdentity issuer,
                         const multibody_model::MultibodyModel& model,
                         double initial_time_seconds,
                         SystemInternalStateLayout internal_state_layout,
                         int nominal_force_component_count,
                         int held_active_torque_count,
                         int body_wrench_count,
                         const forces::WheelRailContactForcePlan*
                             contact_force_plan,
                         std::unique_ptr<forces::WheelRailContactForceWorkspace>
                             contact_force_workspace,
                         const multibody_constraints::MultibodyConstraints* constraints);

    void SetAvailableCoreCount(std::optional<std::uint64_t> core_count);

    internal::SystemIdentity issuer_;
    double time_seconds_;
    std::unique_ptr<multibody_model::MultibodyEvaluationContext>
        multibody_context_;
    std::unique_ptr<multibody_model::ForwardDynamicsWorkspace>
        forward_dynamics_workspace_;
    std::unique_ptr<multibody_constraints::ConstraintWorkspace> constraint_workspace_;
    SystemInternalStateLayout internal_state_layout_;
    Eigen::VectorXd internal_state_;
    /// Context-local, written by start-up assembly and read thereafter.  It is
    /// not part of the continuous state and nothing integrates it; the system
    /// bridge explicitly copies it into its trial context so RHS evaluations
    /// nevertheless see the accepted value.
    Eigen::VectorXd nominal_forces_;
    /// Context-local like the nominal forces, and copied with them.
    std::vector<double> nominal_rail_offsets_meters_;
    HeldInputs held_inputs_;
    /// The wrenches the force plan produces, sized once. It belongs to the
    /// context so that two contexts of one system never write one buffer.
    std::vector<multibody_model::AppliedBodyWrench> body_wrenches_;
    std::unique_ptr<forces::WheelRailContactForceWorkspace>
        contact_force_workspace_;
    std::optional<std::uint64_t> core_count_;
    bool wheel_rail_contact_is_timed_{false};
    double timed_wheel_rail_contact_seconds_{0.0};
    Eigen::VectorXd internal_state_derivatives_;
    /// Scratch for the multibody facade's own [qdot; vdot], which is shorter
    /// than this system's state.  It belongs to the context and not to the
    /// frozen plan, so two contexts never write the same buffer.
    Eigen::VectorXd multibody_state_time_derivatives_;
    std::optional<double> trial_interval_start_seconds_;
};

}  // namespace orvd::system_assembly
