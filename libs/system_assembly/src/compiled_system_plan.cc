#include "orvd/system_assembly/compiled_system_plan.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/time_function.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/multibody_model.h"
#include "orvd/track_geometry/track_station_projection.h"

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

void CompiledSystemPlan::SetStateWithHistory(
    SystemRuntimeContext& destination, double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
    const SystemRuntimeContext& source) const {
    if (destination.issuer_ != source.issuer_) {
        throw std::invalid_argument(
            "system instance: the runtime context belongs to a different system");
    }
    system_->SetTimeContinuousStateAndWheelRailProjectionHints(
        destination, time_seconds, continuous_state,
        source.wheel_rail_projection_station_hints_meters());
}

bool CompiledSystemPlan::UpdateStepHistory(SystemRuntimeContext& candidate) const {
    system_->UpdateWheelRailProjectionStationHints(candidate);
    return !candidate.wheel_rail_projection_station_hints_meters().empty();
}

void CompiledSystemPlan::SeedEvaluationCachesFrom(
    const SystemRuntimeContext& base, SystemRuntimeContext& destination) const {
    if (base.issuer_ != destination.issuer_) {
        throw std::invalid_argument(
            "system instance: exact wheel-rail cache seed contexts belong to different "
            "system instances");
    }
    if (base.contact_force_workspace_ && destination.contact_force_workspace_) {
        forces::internal::SeedExactWheelRailContactEvaluationCaches(
            *base.contact_force_workspace_, *destination.contact_force_workspace_);
    } else if (base.contact_force_workspace_ || destination.contact_force_workspace_) {
        throw std::invalid_argument(
            "system instance: exact wheel-rail cache seed contexts disagree about contact "
            "workspace ownership");
    }
}

bool CompiledSystemPlan::IsRecoverableTrialFailure(
    const std::exception_ptr& failure) const noexcept {
    if (!failure) {
        return false;
    }
    try {
        std::rethrow_exception(failure);
    } catch (const track_geometry::TrackStationProjectionIterationLimit&) {
        return true;
    } catch (const multibody_constraints::ConstraintFailure&) {
        return true;
    } catch (...) {
        return false;
    }
}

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
    CalcMultibodyStateTimeDerivatives(
        context, EvaluateForceSources(context, context.trial_interval_start_seconds_));
    const auto z = system_->internal_state_range();
    state_time_derivatives.head(z.start()) = context.multibody_state_time_derivatives_;
    state_time_derivatives.tail(z.size()) = context.internal_state_derivatives_;
}

std::string CompiledSystemPlan::DescribeStateDerivative(int index) const {
    if (index < 0 || index >= system_->continuous_state_size()) {
        throw std::out_of_range("compiled system plan: derivative index out of range");
    }
    const auto tyres = system_->tyre_lateral_force_state_range();
    if (index >= tyres.start()) {
        return std::format("tyre '{}' lateral force rate",
                           system_->tyre_road_contact_force_plan()->tyre_name(index - tyres.start()));
    }
    const auto series = system_->series_spring_damper_force_state_range();
    if (index >= series.start()) {
        return std::format("series damper '{}' force rate",
                           system_->force_plan()->series_force_name(index - series.start()));
    }

    const auto& model = system_->multibody_model();
    const int v_start = system_->generalized_velocities_state_range().start();
    const bool acceleration = index >= v_start;
    for (const auto& block : model.coordinate_blocks()) {
        const int local = acceleration ? index - v_start - block.velocities.start()
                                       : index - block.positions.start();
        const int size = acceleration ? block.velocities.size() : block.positions.size();
        if (local < 0 || local >= size) continue;
        using enum multibody_model::MechanicalCoordinateKind;
        if (const auto* body = std::get_if<multibody_model::RigidBodyHandle>(&block.owner)) {
            const auto name = model.GetRigidBodyName(*body);
            if (block.kind == kFreeQuaternion && !acceleration) {
                return std::format("body '{}' quaternion {} rate", name, "wxyz"[local]);
            }
            const char* quantity = block.kind == kFreeQuaternion
                ? "angular acceleration" : (acceleration ? "linear acceleration" : "linear velocity");
            return std::format("body '{}' {} {}", name, quantity, "xyz"[local]);
        }
        const auto name = model.GetJointName(std::get<multibody_model::JointHandle>(block.owner));
        if (block.kind == kBallRpy) {
            constexpr const char* rates[] = {"roll rate", "pitch rate", "yaw rate"};
            if (!acceleration) return std::format("joint '{}' {}", name, rates[local]);
            return std::format("joint '{}' angular acceleration {}", name, "xyz"[local]);
        }
        return std::format("joint '{}' {} {}", name, block.kind == kRevolute ? "angular" : "linear",
                           acceleration ? "acceleration" : "velocity");
    }
    throw std::logic_error("compiled system plan: derivative outside coordinate blocks");
}

void CompiledSystemPlan::CalcMultibodyStateTimeDerivatives(
    SystemRuntimeContext& context, const MultibodyComponentView& component) const {
    // The facade writes [qdot; vdot], which is shorter than this system's
    // state. The scratch it writes into belongs to the context, so evaluating
    // two contexts of one system never shares a buffer.
    component.model().CalcStateTimeDerivatives(
        component.context(), context.body_wrenches_, {}, {},
        component.forward_dynamics_workspace(),
        context.multibody_state_time_derivatives_);
    if (const auto* constraints = system_->constraints()) {
        constraints->ApplyConstraintForces(
            component.context(), *component.constraint_workspace(),
            context.multibody_state_time_derivatives_.tail(
                component.model().num_generalized_velocities()));
    }
}

std::vector<multibody_model::JointReaction> CompiledSystemPlan::CalcJointReactions(
    SystemRuntimeContext& context, const Eigen::VectorXd* multipliers) const {
    const MultibodyComponentView component = EvaluateForceSources(context);
    const auto* constraints = system_->constraints();
    if (constraints == nullptr) {
        return component.model().CalcJointReactions(
            component.context(), context.body_wrenches_, {}, {},
            component.forward_dynamics_workspace());
    }
    if (multipliers == nullptr) {
        CalcMultibodyStateTimeDerivatives(context, component);
        multipliers = &component.constraint_workspace()->multipliers();
    }
    std::vector<multibody_model::AppliedBodyWrench> body_wrenches = context.body_wrenches_;
    std::vector<multibody_model::AppliedRevoluteJointTorque> torques;
    std::vector<multibody_model::AppliedPrismaticJointForce> forces;
    constraints->AppendAppliedLoads(component.context(), *multipliers, body_wrenches, torques,
                                    forces);
    return component.model().CalcJointReactions(
        component.context(), body_wrenches, torques, forces,
        component.forward_dynamics_workspace());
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
    Eigen::VectorXd of_constraints = Eigen::VectorXd::Zero(nv);
    if (system_->constraints()) {
        CalcMultibodyStateTimeDerivatives(context, component);
        const auto& workspace = *component.constraint_workspace();
        of_constraints = workspace.velocity_jacobian().transpose() * workspace.multipliers();
    }
    return {.required = std::move(required),
            .vehicle = applied(layout.vehicle),
            .wheel_rail = applied(layout.wheel_rail),
            .active_torque = applied(layout.active_torque),
            .tyre_road = applied(layout.tyre_road),
            .constraints = std::move(of_constraints)};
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

void CompiledSystemPlan::RequireIndependentConstraints(SystemRuntimeContext& context) const {
    const MultibodyComponentView component =
        system_->GetMultibodyComponentView(context, derivative_component_);
    system_->constraints()->RequireIndependentEquations(component.context(),
                                                        *component.constraint_workspace());
}

void CompiledSystemPlan::CorrectStepEnd(const Eigen::Ref<const Eigen::VectorXd>& step_start_state,
                                        SystemRuntimeContext& context) const {
    const MultibodyComponentView component =
        system_->GetMultibodyComponentView(context, derivative_component_);
    const auto positions = system_->generalized_positions_state_range();
    system_->constraints()->CloseStateReachedFrom(
        step_start_state.segment(positions.start(), positions.size()), component.context(),
        *component.constraint_workspace());
}

std::optional<std::string> CompiledSystemPlan::DescribeSingularPosition(
    SystemRuntimeContext& context) const {
    const MultibodyComponentView component =
        system_->GetMultibodyComponentView(context, derivative_component_);
    return system_->constraints()->DescribeSingularPosition(component.context(),
                                                            *component.constraint_workspace());
}

std::optional<double> CompiledSystemPlan::NextRequiredStepTime(
    double current_time_seconds, double target_time_seconds) const {
    const auto* plan = system_->force_plan();
    if (!plan) return std::nullopt;
    const auto times = plan->required_step_times_seconds();
    if (times.empty()) return std::nullopt;
    const auto next = std::ranges::upper_bound(
        times, forces::RoundStepTimeToNanosecond(current_time_seconds));
    if (next == times.end() || *next >= forces::RoundStepTimeToNanosecond(target_time_seconds))
        return std::nullopt;
    return *next;
}

void CompiledSystemPlan::BeginTrialInterval(SystemRuntimeContext& trial) const {
    const auto* plan = system_->force_plan();
    if (plan && !plan->rate_jump_times_seconds().empty())
        trial.trial_interval_start_seconds_ = forces::RoundStepTimeToNanosecond(trial.time_seconds());
}

bool CompiledSystemPlan::ReachedDerivativeJump(const SystemRuntimeContext& trial) const {
    if (!trial.trial_interval_start_seconds_) return false;
    const auto jumps = system_->force_plan()->rate_jump_times_seconds();
    const auto next = std::ranges::upper_bound(jumps, *trial.trial_interval_start_seconds_);
    return next != jumps.end() && *next <= forces::RoundStepTimeToNanosecond(trial.time_seconds());
}

MultibodyComponentView CompiledSystemPlan::EvaluateForceSources(
    SystemRuntimeContext& context, std::optional<double> interval_start_seconds) const {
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
            context.time_seconds(), component.context(), context.series_spring_damper_forces(),
            context.nominal_forces_, WrenchesIn(layout.vehicle, context.body_wrenches_),
            zdot(states.series_force), interval_start_seconds);
    }
    if (const auto* wheel_rail = system_->wheel_rail_contact_force_plan()) {
        const Stopwatch timed(context.wheel_rail_contact_is_timed_
                                  ? &context.timed_wheel_rail_contact_seconds_
                                  : nullptr);
        wheel_rail->CalcAppliedForces(
            component.context(), *context.contact_force_workspace_,
            context.wheel_rail_projection_station_hints_meters(),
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
