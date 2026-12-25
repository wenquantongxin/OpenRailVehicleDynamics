#pragma once

/// @file
/// A frozen executable system and its uniquely owned runtime state.

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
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
struct WheelRailContactInterfaceObservation;
struct WheelRailContactSolverObservation;
}

namespace orvd::system_assembly {

class CompiledSystemPlan;
class SystemInstance;
class SystemRuntimeContext;

namespace internal {
using SystemIdentity = std::uint64_t;

// Seeds only exact wheel--rail input-key/result caches between two contexts
// of the same system, whose contact workspaces solve by the same method. The
// caches are evaluation accelerators, not state.
void SeedExactWheelRailContactEvaluationCaches(
    const SystemRuntimeContext& source, SystemRuntimeContext& destination);
}

/// The stable identity of the first multibody component in one system.
class MultibodyComponentIndex {
   public:
    [[nodiscard]] bool operator==(const MultibodyComponentIndex&) const =
        default;

   private:
    friend class SystemInstance;
    MultibodyComponentIndex(internal::SystemIdentity system_identity,
                            int ordinal)
        : system_identity_(system_identity), ordinal_(ordinal) {}

    internal::SystemIdentity system_identity_{0};
    int ordinal_{-1};
};

/// A translational spring-damper's context-local nominal-force slot.
///
/// Resolved once by name, then carried as a system-bound typed index.  It is
/// neither an array subscript nor interchangeable with another force family.
class TranslationalSpringDamperIndex {
   public:
    [[nodiscard]] bool operator==(
        const TranslationalSpringDamperIndex&) const = default;

   private:
    friend class SystemInstance;
    TranslationalSpringDamperIndex(internal::SystemIdentity system_identity,
                                   int ordinal)
        : system_identity_(system_identity), ordinal_(ordinal) {}

    internal::SystemIdentity system_identity_{0};
    int ordinal_{-1};
};

/// A point-to-point hysteretic spring's context-local nominal-force slot.
class PointToPointHystereticSpringIndex {
   public:
    [[nodiscard]] bool operator==(
        const PointToPointHystereticSpringIndex&) const = default;

   private:
    friend class SystemInstance;
    PointToPointHystereticSpringIndex(internal::SystemIdentity system_identity,
                                      int ordinal)
        : system_identity_(system_identity), ordinal_(ordinal) {}

    internal::SystemIdentity system_identity_{0};
    int ordinal_{-1};
};

/// One series spring-viscous damper's force-state component.
class SeriesSpringViscousDamperIndex {
   public:
    [[nodiscard]] bool operator==(
        const SeriesSpringViscousDamperIndex&) const = default;

   private:
    friend class SystemInstance;
    SeriesSpringViscousDamperIndex(internal::SystemIdentity system_identity,
                                   int ordinal)
        : system_identity_(system_identity), ordinal_(ordinal) {}

    internal::SystemIdentity system_identity_{0};
    int ordinal_{-1};
};

/// One point-to-point series spring-bilinear damper's force-state component.
class PointToPointSeriesSpringBilinearDamperIndex {
   public:
    [[nodiscard]] bool operator==(
        const PointToPointSeriesSpringBilinearDamperIndex&) const = default;

   private:
    friend class SystemInstance;
    PointToPointSeriesSpringBilinearDamperIndex(
        internal::SystemIdentity system_identity, int ordinal)
        : system_identity_(system_identity), ordinal_(ordinal) {}

    internal::SystemIdentity system_identity_{0};
    int ordinal_{-1};
};

/// One frozen block in the whole-system continuous vector.
class SystemContinuousStateRange {
   public:
    [[nodiscard]] int start() const { return start_; }
    [[nodiscard]] int size() const { return size_; }
    [[nodiscard]] bool operator==(const SystemContinuousStateRange&) const =
        default;

   private:
    friend class SystemInstance;
    SystemContinuousStateRange(int start, int size)
        : start_(start), size_(size) {}

    int start_{};
    int size_{};
};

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
/// It owns exactly one time value, one multibody evaluation context, the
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

    /// The local projection branch currently held by this context for each
    /// unique wheel-rail carrier. It is accepted history in a public context
    /// and candidate history in the integrator's trial context. Empty when this
    /// system has no contact force plan. The values are numerical history, not
    /// continuous physical state.
    [[nodiscard]] std::span<const double>
    wheel_rail_projection_station_hints_meters() const {
        return wheel_rail_projection_station_hints_meters_;
    }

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
    friend void internal::SeedExactWheelRailContactEvaluationCaches(
        const SystemRuntimeContext&, SystemRuntimeContext&);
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
    std::vector<double> wheel_rail_projection_station_hints_meters_;
    bool wheel_rail_contact_is_timed_{false};
    double timed_wheel_rail_contact_seconds_{0.0};
    Eigen::VectorXd internal_state_derivatives_;
    /// Scratch for the multibody facade's own [qdot; vdot], which is shorter
    /// than this system's state.  It belongs to the context and not to the
    /// frozen plan, so two contexts never write the same buffer.
    Eigen::VectorXd multibody_state_time_derivatives_;
};

/// A short-lived, non-owning view of the executable multibody component.
///
/// The view intentionally does not forward the model's calculation API.  Its
/// references are the existing model, its one authoritative runtime state, and
/// the preallocated call workspaces.
class MultibodyComponentView {
   public:
    [[nodiscard]] const multibody_model::MultibodyModel& model() const;
    [[nodiscard]] multibody_model::MultibodyEvaluationContext& context() const;
    [[nodiscard]] multibody_model::ForwardDynamicsWorkspace&
    forward_dynamics_workspace() const;
    /// For the calls of SystemInstance::constraints(), and null where that is.
    [[nodiscard]] multibody_constraints::ConstraintWorkspace* constraint_workspace() const {
        return constraint_workspace_;
    }

   private:
    friend class SystemInstance;
    MultibodyComponentView(
        const multibody_model::MultibodyModel& model,
        multibody_model::MultibodyEvaluationContext& context,
        multibody_model::ForwardDynamicsWorkspace& forward_dynamics_workspace,
        multibody_constraints::ConstraintWorkspace* constraint_workspace)
        : model_(&model),
          context_(&context),
          forward_dynamics_workspace_(&forward_dynamics_workspace),
          constraint_workspace_(constraint_workspace) {}

    const multibody_model::MultibodyModel* model_;
    multibody_model::MultibodyEvaluationContext* context_;
    multibody_model::ForwardDynamicsWorkspace* forward_dynamics_workspace_;
    multibody_constraints::ConstraintWorkspace* constraint_workspace_;
};

/// The frozen executable form of a `SystemAssemblyDescription`.
class SystemInstance {
   public:
    explicit SystemInstance(const SystemAssemblyDescription& description);

    SystemInstance(const SystemInstance&) = delete;
    SystemInstance& operator=(const SystemInstance&) = delete;
    SystemInstance(SystemInstance&&) = delete;
    SystemInstance& operator=(SystemInstance&&) = delete;

    [[nodiscard]] const multibody_model::MultibodyModel& multibody_model() const {
        return *multibody_model_;
    }

    /// The vehicle's force elements, or null when the system carries none.
    [[nodiscard]] const forces::VehicleForcePlan* force_plan() const {
        return force_plans_.vehicle;
    }

    [[nodiscard]] const forces::WheelRailContactForcePlan* wheel_rail_contact_force_plan()
        const {
        return force_plans_.wheel_rail;
    }

    [[nodiscard]] const forces::ActiveTorqueCouplePlan* active_torque_plan() const {
        return force_plans_.active_torque;
    }

    [[nodiscard]] const forces::TyreRoadContactForcePlan* tyre_road_contact_force_plan() const {
        return force_plans_.tyre_road;
    }

    /// What holds bodies together besides the joints, or null.
    [[nodiscard]] const multibody_constraints::MultibodyConstraints* constraints() const {
        return constraints_;
    }

    [[nodiscard]] const SystemBodyWrenchLayout& body_wrench_layout() const {
        return body_wrench_layout_;
    }

    [[nodiscard]] const SystemInternalStateLayout& internal_state_layout() const {
        return internal_state_layout_;
    }

    [[nodiscard]] int vehicle_body_wrench_count() const {
        return body_wrench_layout_.vehicle.size;
    }
    [[nodiscard]] int wheel_rail_body_wrench_count() const {
        return body_wrench_layout_.wheel_rail.size;
    }
    [[nodiscard]] int active_torque_body_wrench_count() const {
        return body_wrench_layout_.active_torque.size;
    }
    [[nodiscard]] int held_active_torque_count() const {
        return held_active_torque_count_;
    }

    [[nodiscard]] MultibodyComponentIndex multibody_component() const;
    [[nodiscard]] SystemContinuousStateRange generalized_positions_state_range()
        const;
    [[nodiscard]] SystemContinuousStateRange generalized_velocities_state_range()
        const;

    /// Where all series dampers' force state sits in the
    /// contiguous vector.  A size of zero says the system declared none.
    [[nodiscard]] SystemContinuousStateRange
    series_spring_damper_force_state_range() const;
    [[nodiscard]] SystemContinuousStateRange tyre_lateral_force_state_range() const;
    [[nodiscard]] SystemContinuousStateRange internal_state_range() const;

    /// Resolves a force-element name once at setup time.  Evaluation remains
    /// entirely ordinal and performs no string lookup.
    [[nodiscard]] TranslationalSpringDamperIndex
    GetTranslationalSpringDamperIndexByName(std::string_view name) const;
    [[nodiscard]] PointToPointHystereticSpringIndex
    GetPointToPointHystereticSpringIndexByName(std::string_view name) const;
    [[nodiscard]] SeriesSpringViscousDamperIndex
    GetSeriesSpringViscousDamperIndexByName(std::string_view name) const;
    [[nodiscard]] PointToPointSeriesSpringBilinearDamperIndex
    GetPointToPointSeriesSpringBilinearDamperIndexByName(
        std::string_view name) const;

    /// The one-component state range belonging to a named series element.
    [[nodiscard]] SystemContinuousStateRange
    series_spring_damper_force_state_range(
        SeriesSpringViscousDamperIndex element) const;
    [[nodiscard]] SystemContinuousStateRange
    series_spring_damper_force_state_range(
        PointToPointSeriesSpringBilinearDamperIndex element) const;

    [[nodiscard]] int continuous_state_size() const;

    /// Creates the default physical state at an explicit finite time.
    [[nodiscard]] std::unique_ptr<SystemRuntimeContext>
    CreateDefaultRuntimeContext(double initial_time_seconds) const;

    /// The same, for the two ends of a finite difference: its wheel-rail
    /// contact is solved by the contact theory's method for finite differences.
    /// Where the theory has one method, this is the context above.
    [[nodiscard]] std::unique_ptr<SystemRuntimeContext>
    CreateFiniteDifferenceRuntimeContext(double initial_time_seconds) const;

    /// Whether the wheel-rail contact theory solves for finite differences by
    /// a method of its own. A finite difference taken in finite-difference
    /// contexts then takes both its ends from them and neither from any other.
    [[nodiscard]] bool uses_distinct_finite_difference_method() const;

    /// Copies the frozen `[q; v; z]` continuous-state layout into `output`.
    /// `output` must already have `continuous_state_size()` entries.
    void CopyContinuousState(
        const SystemRuntimeContext& context,
        Eigen::Ref<Eigen::VectorXd> output) const;

    /// Replaces the frozen `[q; v; z]` state as one transaction.
    ///
    /// This is the contiguous-vector bridge used by ODE backends.  The q and v
    /// parts are mapped directly into the authoritative multibody state; no
    /// mirrored system state is kept.  The context's current time is retained.
    void SetContinuousState(
        SystemRuntimeContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& continuous_state) const;

    /// Replaces the finite time and complete `[q; v; z]` state as one
    /// transaction.
    ///
    /// Every check precedes every write: the time and complete state are
    /// validated, including the force-state finiteness and the model's own
    /// conditions on q and v, which
    /// that facade validates before it writes anything of its own.  A refusal
    /// therefore leaves time, q, v and z all unchanged — including a refusal
    /// that only the force state earns, which is checked before q and v are
    /// touched.
    void SetTimeAndContinuousState(
        SystemRuntimeContext& context, double time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& continuous_state) const;

    /// Replaces time, `[q;v;z]`, and the wheel-rail projection history as one
    /// accepted transaction. Every check precedes every write.
    void SetTimeContinuousStateAndWheelRailProjectionHints(
        SystemRuntimeContext& context, double time_seconds,
        const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
        std::span<const double> projection_station_hints_meters) const;

    /// Reprojects every unique contact carrier at the state currently installed
    /// in `context`, using that context's latest accepted/candidate station as
    /// the local seed. All hints are replaced only after every carrier succeeds.
    /// No wheel contact kernel is evaluated.
    void UpdateWheelRailProjectionStationHints(
        SystemRuntimeContext& context) const;

    /// States the nominal force of one translational element in this context.
    ///
    /// A start-up assembly writes these once; they are read on every evaluation
    /// and never integrated.  Two contexts of one system hold their own.
    ///
    /// @throws std::invalid_argument if the context or the index is foreign or
    /// the force is not finite; nothing is written.
    void SetNominalForce(
        SystemRuntimeContext& context,
        TranslationalSpringDamperIndex element,
        const Eigen::Vector3d&
            nominal_force_on_reference_end_in_reference_frame_newtons) const;
    /// The same for the spring force of one point-to-point hysteretic spring at
    /// its nominal length, positive in tension.
    void SetNominalForce(SystemRuntimeContext& context,
                         PointToPointHystereticSpringIndex element,
                         double nominal_axial_force_newtons) const;

    /// States the nominal rail offset of every wheel-rail interface in this
    /// context, in the contact plan's interface order.
    ///
    /// @throws std::invalid_argument if the context is foreign, the count is
    /// not the plan's interface count or an offset is not finite; nothing is
    /// written.
    void SetNominalRailOffsets(SystemRuntimeContext& context,
                               std::span<const double> offsets_meters) const;

    /// Calibrates the nominal rail offsets in the state of this context so
    /// that every wheel-rail interface carries its target vertical support, as
    /// WheelRailContactForcePlan::CalcNominalRailOffsets describes. The targets
    /// follow the contact plan's interface order.
    void CalibrateNominalRailOffsets(
        SystemRuntimeContext& context,
        std::span<const double> target_vertical_support_forces_newtons) const;

    /// Evaluates the wheel-rail contact in the state of this context, with its
    /// projection hints and nominal rail offsets, and gives the observation of
    /// every interface in the contact plan's order. An evaluation of the
    /// forces in the same state then finds the loads already solved. The
    /// solver observations are asked for as
    /// WheelRailContactForcePlan::CalcAppliedForcesAndObservations describes.
    void CalcWheelRailContactObservations(
        SystemRuntimeContext& context,
        std::span<forces::WheelRailContactInterfaceObservation> interface_observations,
        std::span<forces::WheelRailContactSolverObservation> solver_observations = {}) const;

    /// Starts or stops timing the wheel-rail contact evaluations of this
    /// context. None is timed until asked: reading the clock shows in the time
    /// of a fast contact theory.
    void TimeWheelRailContact(SystemRuntimeContext& context, bool timed) const;

    /// Sets the supplied held inputs together at an event boundary.
    /// A foreign context, wrong count or non-finite input leaves both groups
    /// and their frame poses unchanged.
    void SetHeldInputs(SystemRuntimeContext& context, HeldInputUpdate update) const;

    /// Copies every currently admitted item of context-local data.
    ///
    /// These are joint damping, nominal forces, nominal rail offsets and held
    /// inputs with their frame poses, and the start used to measure the constraints.
    /// Time, q, v, z, projection history and evaluation scratch are not copied.
    /// Both identities are checked before any destination category is written.
    void CopyContextLocalData(const SystemRuntimeContext& source,
                              SystemRuntimeContext& destination) const;

    /// Resolves the stable component index to direct references.  No name or
    /// run-time type lookup occurs on this path.
    ///
    /// @throws std::invalid_argument if either argument belongs to another
    /// system instance.
    [[nodiscard]] MultibodyComponentView GetMultibodyComponentView(
        SystemRuntimeContext& context, MultibodyComponentIndex component) const;

   private:
    [[nodiscard]] std::unique_ptr<SystemRuntimeContext> CreateRuntimeContext(
        double initial_time_seconds,
        std::unique_ptr<forces::WheelRailContactForceWorkspace>
            contact_force_workspace) const;

    void RequireNominalForceOfThisSystem(const SystemRuntimeContext& context,
                                         internal::SystemIdentity element_identity,
                                         bool finite) const;

    internal::SystemIdentity identity_;
    const multibody_model::MultibodyModel* multibody_model_;
    int generalized_position_count_{};
    int generalized_velocity_count_{};
    SystemInternalStateLayout internal_state_layout_;
    int nominal_force_component_count_{};
    SystemForcePlans force_plans_;
    const multibody_constraints::MultibodyConstraints* constraints_;
    SystemBodyWrenchLayout body_wrench_layout_;
    int held_active_torque_count_{};
};

}  // namespace orvd::system_assembly
