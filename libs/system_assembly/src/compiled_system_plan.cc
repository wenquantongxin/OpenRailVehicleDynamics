#include "orvd/system_assembly/compiled_system_plan.h"

#include <chrono>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::system_assembly {
namespace {

// Adds the wall time of its life to a total where one is kept, however the life
// ends.
class Stopwatch final {
   public:
    explicit Stopwatch(double* total_seconds)
        : total_seconds_(total_seconds),
          begin_(total_seconds ? Clock::now() : Clock::time_point{}) {}
    ~Stopwatch() {
        if (total_seconds_) {
            *total_seconds_ += std::chrono::duration<double>(Clock::now() - begin_).count();
        }
    }
    Stopwatch(const Stopwatch&) = delete;
    Stopwatch& operator=(const Stopwatch&) = delete;

   private:
    using Clock = std::chrono::steady_clock;
    double* total_seconds_;
    Clock::time_point begin_;
};

std::span<multibody_model::AppliedBodyWrench> WrenchesIn(
    BodyWrenchSlice slice, std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) {
    return std::span(body_wrenches).subspan(
        static_cast<std::size_t>(slice.start), static_cast<std::size_t>(slice.size));
}

}  // namespace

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

GeneralizedForceBalance CompiledSystemPlan::CalcGeneralizedForceBalance(
    SystemRuntimeContext& context,
    const Eigen::VectorXd& generalized_velocity_derivatives) const {
    const MultibodyComponentView component = EvaluateForceSources(context);
    const auto& model = component.model();
    const auto& layout = system_->body_wrench_layout();
    const int nv = model.num_generalized_velocities();

    Eigen::VectorXd required(nv);
    model.CalcRequiredGeneralizedForces(
        component.context(), generalized_velocity_derivatives, required);
    const auto applied = [&](BodyWrenchSlice slice) {
        Eigen::VectorXd generalized_forces(nv);
        model.CalcBodyWrenchAppliedGeneralizedForces(
            component.context(), WrenchesIn(slice, context.body_wrenches_), generalized_forces);
        return generalized_forces;
    };
    return {.required = std::move(required),
            .vehicle = applied(layout.vehicle),
            .wheel_rail = applied(layout.wheel_rail),
            .active_torque = applied(layout.active_torque),
            .tyre_road = applied(layout.tyre_road)};
}

Eigen::VectorXd CompiledSystemPlan::CalcSteadyInternalStates(SystemRuntimeContext& context) const {
    const MultibodyComponentView component =
        system_->GetMultibodyComponentView(context, derivative_component_);
    const auto& layout = system_->internal_state_layout();
    Eigen::VectorXd steady(layout.size());
    if (const auto* vehicle = system_->force_plan())
        steady.segment(layout.series_force.start, layout.series_force.size) =
            vehicle->CalcSteadySeriesForces(component.context());
    if (const auto* tyres = system_->tyre_road_contact_force_plan())
        steady.segment(layout.tyre_lateral_force.start, layout.tyre_lateral_force.size) =
            tyres->CalcSteadyLateralForces(component.context());
    return steady;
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
    if (const auto* vehicle = system_->force_plan()) {
        vehicle->CalcAppliedForces(
            component.context(), context.series_spring_damper_forces(),
            context.nominal_forces_, WrenchesIn(layout.vehicle, context.body_wrenches_),
            zdot(states.series_force));
    }
    if (const auto* wheel_rail = system_->wheel_rail_contact_force_plan()) {
        const Stopwatch timed(context.wheel_rail_contact_is_timed_
                                  ? &context.timed_wheel_rail_contact_seconds_
                                  : nullptr);
        wheel_rail->CalcAppliedForces(
            component.context(), *context.contact_force_workspace_,
            context.wheel_rail_projection_station_hints_meters_,
            context.nominal_rail_offsets_meters_,
            WrenchesIn(layout.wheel_rail, context.body_wrenches_));
    }
    if (const auto* torque = system_->active_torque_plan()) {
        const auto& held = context.held_inputs().torques_newton_metres;
        torque->CalcAppliedForces(
            component.context(), {held.data(), static_cast<std::size_t>(held.size())},
            WrenchesIn(layout.active_torque, context.body_wrenches_));
    }
    if (const auto* tyres = system_->tyre_road_contact_force_plan()) {
        tyres->CalcAppliedForces(component.context(), context.tyre_lateral_forces(),
                                 WrenchesIn(layout.tyre_road, context.body_wrenches_),
                                 zdot(states.tyre_lateral_force));
    }
    return component;
}

}  // namespace orvd::system_assembly
