#pragma once

/// @file
/// The immutable, model-neutral description of the first executable system.
///
/// The first consumer is one finalized multibody component.  Its continuous
/// state consists of q and v, its physical parameters remain the component's
/// typed context-local records, and its output is the time derivative of every
/// state block the description declares.
///
/// Force plans bind to this component. Stateful plans contribute named blocks
/// to z in the order series force, tyre lateral force. Applied body wrenches
/// use the independent force-source order below.

#include <functional>

namespace orvd::forces {
class ActiveTorqueCouplePlan;
class TyreRoadContactForcePlan;
class VehicleForcePlan;
class WheelRailContactForcePlan;
}

namespace orvd::multibody_model {
class MultibodyModel;
}

namespace orvd::system_assembly {

/// Optional force sources compiled against a single multibody model.
struct SystemForcePlans {
    const forces::VehicleForcePlan* vehicle{};
    const forces::WheelRailContactForcePlan* wheel_rail{};
    const forces::ActiveTorqueCouplePlan* active_torque{};
    const forces::TyreRoadContactForcePlan* tyre_road{};
};

struct BodyWrenchSlice {
    int start{};
    int size{};
};

/// The contiguous slices written by the force plans, in accumulation order.
struct SystemBodyWrenchLayout {
    BodyWrenchSlice vehicle;
    BodyWrenchSlice wheel_rail;
    BodyWrenchSlice active_torque;
    BodyWrenchSlice tyre_road;

    [[nodiscard]] int size() const { return tyre_road.start + tyre_road.size; }
};

/// Offsets are relative to z, also used for zdot.
struct InternalStateSlice {
    int start{};
    int size{};

    [[nodiscard]] int end() const { return start + size; }
};

struct SystemInternalStateLayout {
    InternalStateSlice series_force;
    InternalStateSlice tyre_lateral_force;

    [[nodiscard]] int size() const { return tyre_lateral_force.end(); }
};

class SystemAssemblyDescription {
   public:
    /// The finalized model and each present plan must outlive every system
    /// compiled from this description. All plans must belong to that model.
    explicit SystemAssemblyDescription(
        std::reference_wrapper<const multibody_model::MultibodyModel> model,
        SystemForcePlans plans = {});

    SystemAssemblyDescription(const SystemAssemblyDescription&) = delete;
    SystemAssemblyDescription& operator=(const SystemAssemblyDescription&) =
        delete;
    SystemAssemblyDescription(SystemAssemblyDescription&&) = delete;
    SystemAssemblyDescription& operator=(SystemAssemblyDescription&&) = delete;

    /// The sole component in the first assembly contract.
    [[nodiscard]] const multibody_model::MultibodyModel& multibody_model() const;

    [[nodiscard]] const SystemForcePlans& force_plans() const { return force_plans_; }
    [[nodiscard]] const SystemBodyWrenchLayout& body_wrench_layout() const {
        return body_wrench_layout_;
    }

    /// Sizes of the distinct continuous-state blocks, in state order.
    [[nodiscard]] int generalized_position_count() const;
    [[nodiscard]] int generalized_velocity_count() const;
    [[nodiscard]] const SystemInternalStateLayout& internal_state_layout() const {
        return internal_state_layout_;
    }
    [[nodiscard]] int series_spring_damper_force_state_count() const {
        return internal_state_layout_.series_force.size;
    }

    /// Three components per translational element, all zero until a resolved
    /// start-up state fills them in a context.
    [[nodiscard]] int nominal_force_component_count() const;

    [[nodiscard]] int held_active_torque_count() const;

    /// Size of the output [qdot; vdot; zdot].
    [[nodiscard]] int state_time_derivative_size() const;

   private:
    const multibody_model::MultibodyModel& model_;
    SystemForcePlans force_plans_;
    SystemBodyWrenchLayout body_wrench_layout_;
    SystemInternalStateLayout internal_state_layout_;
};

}  // namespace orvd::system_assembly
