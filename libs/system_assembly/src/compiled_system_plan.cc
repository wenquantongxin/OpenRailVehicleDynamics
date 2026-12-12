#include "orvd/system_assembly/compiled_system_plan.h"

#include <span>
#include <stdexcept>
#include <string>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::system_assembly {

CompiledSystemPlan::CompiledSystemPlan(const SystemInstance& system)
    : system_(&system), derivative_component_(system.multibody_component()) {}

void CompiledSystemPlan::CalcStateTimeDerivatives(
    SystemRuntimeContext& context,
    Eigen::VectorXd& state_time_derivatives) const {
    const int state_size = system_->continuous_state_size();
    if (state_time_derivatives.size() != state_size) {
        throw std::invalid_argument(
            "compiled system plan: the derivative output has " +
            std::to_string(state_time_derivatives.size()) +
            " entries, but this system has " + std::to_string(state_size) +
            "; nothing was written");
    }
    const MultibodyComponentView component = EvaluateForceSources(context);

    // The facade writes [qdot; vdot], which is shorter than this system's
    // state. The scratch it writes into belongs to the context, so evaluating
    // two contexts of one system never shares a buffer.
    component.model().CalcStateTimeDerivatives(
        component.context(), context.body_wrenches_, {}, {},
        component.forward_dynamics_workspace(),
        context.multibody_state_time_derivatives_);
    const auto z = system_->internal_state_range();
    state_time_derivatives.head(z.start()) = context.multibody_state_time_derivatives_;
    state_time_derivatives.tail(z.size()) = context.internal_state_derivatives_;
}

std::vector<multibody_model::JointReaction> CompiledSystemPlan::CalcJointReactions(
    SystemRuntimeContext& context) const {
    const MultibodyComponentView component = EvaluateForceSources(context);
    return component.model().CalcJointReactions(
        component.context(), context.body_wrenches_, component.forward_dynamics_workspace());
}

MultibodyComponentView CompiledSystemPlan::EvaluateForceSources(
    SystemRuntimeContext& context) const {
    const MultibodyComponentView component =
        system_->GetMultibodyComponentView(context, derivative_component_);

    // Every force source once, into disjoint fixed slices of the context's own
    // buffer. Stateful plans also fill their own slice of the internal derivative.
    const auto& layout = system_->body_wrench_layout();
    const auto& states = system_->internal_state_layout();
    const auto zdot = [&](InternalStateSlice slice) {
        return context.internal_state_derivatives_.segment(slice.start, slice.size);
    };
    const auto wrenches = [&](BodyWrenchSlice slice) {
        return std::span(context.body_wrenches_).subspan(
            static_cast<std::size_t>(slice.start), static_cast<std::size_t>(slice.size));
    };
    if (const auto* vehicle = system_->force_plan()) {
        vehicle->CalcAppliedForces(
            component.context(), context.series_spring_damper_forces(),
            context.nominal_forces_, wrenches(layout.vehicle),
            zdot(states.series_force));
    }
    if (const auto* wheel_rail = system_->wheel_rail_contact_force_plan()) {
        wheel_rail->CalcAppliedForces(
            component.context(), *context.contact_force_workspace_,
            context.wheel_rail_projection_station_hints_meters_, wrenches(layout.wheel_rail));
    }
    if (const auto* torque = system_->active_torque_plan()) {
        const auto& held = context.held_inputs().torques_newton_metres;
        torque->CalcAppliedForces(
            component.context(), {held.data(), static_cast<std::size_t>(held.size())},
            wrenches(layout.active_torque));
    }
    if (const auto* tyres = system_->tyre_road_contact_force_plan()) {
        tyres->CalcAppliedForces(component.context(), context.tyre_lateral_forces(),
                                 wrenches(layout.tyre_road), zdot(states.tyre_lateral_force));
    }
    return component;
}

}  // namespace orvd::system_assembly
