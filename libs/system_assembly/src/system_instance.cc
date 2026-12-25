#include "orvd/system_assembly/system_instance.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <stdexcept>
#include <string>

#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/forward_dynamics_workspace.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::system_assembly {
namespace {

internal::SystemIdentity NextSystemIdentity() {
    static std::atomic<internal::SystemIdentity> counter{0};
    return ++counter;
}

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("system instance: " + detail);
}

}  // namespace

SystemRuntimeContext::SystemRuntimeContext(
    internal::SystemIdentity issuer,
    const multibody_model::MultibodyModel& model, double initial_time_seconds,
    SystemInternalStateLayout internal_state_layout,
    int nominal_force_component_count, int held_active_torque_count,
    int body_wrench_count,
    const forces::WheelRailContactForcePlan* contact_force_plan,
    std::unique_ptr<forces::WheelRailContactForceWorkspace>
        contact_force_workspace,
    const multibody_constraints::MultibodyConstraints* constraints)
    : issuer_(issuer),
      time_seconds_(initial_time_seconds),
      multibody_context_(model.CreateDefaultContext()),
      forward_dynamics_workspace_(model.CreateForwardDynamicsWorkspace()),
      constraint_workspace_(
          constraints != nullptr
              ? std::make_unique<multibody_constraints::ConstraintWorkspace>(*constraints)
              : nullptr),
      internal_state_layout_(internal_state_layout),
      internal_state_(Eigen::VectorXd::Zero(internal_state_layout.size())),
      nominal_forces_(Eigen::VectorXd::Zero(nominal_force_component_count)),
      nominal_rail_offsets_meters_(
          contact_force_plan != nullptr
              ? static_cast<std::size_t>(contact_force_plan->interface_count())
              : 0U),
      held_inputs_{Eigen::VectorXd::Zero(static_cast<Eigen::Index>(model.angle_parameter_names().size())),
                   Eigen::VectorXd::Zero(held_active_torque_count)},
      body_wrenches_(static_cast<std::size_t>(body_wrench_count)),
      contact_force_workspace_(std::move(contact_force_workspace)),
      wheel_rail_projection_station_hints_meters_(
          contact_force_plan != nullptr
              ? static_cast<std::size_t>(contact_force_plan->carrier_count())
              : 0U),
      internal_state_derivatives_(Eigen::VectorXd::Zero(internal_state_layout.size())),
      multibody_state_time_derivatives_(
          model.num_generalized_positions() +
          model.num_generalized_velocities()) {
    if (contact_force_plan != nullptr) {
        for (int ordinal = 0; ordinal < contact_force_plan->carrier_count();
             ++ordinal) {
            wheel_rail_projection_station_hints_meters_[
                static_cast<std::size_t>(ordinal)] =
                contact_force_plan->initial_projection_station_meters(ordinal);
        }
    }
}

SystemRuntimeContext::~SystemRuntimeContext() = default;

void internal::SeedExactWheelRailContactEvaluationCaches(
    const SystemRuntimeContext& source, SystemRuntimeContext& destination) {
    if (source.issuer_ != destination.issuer_) {
        Reject("exact wheel-rail cache seed contexts belong to different "
               "system instances");
    }
    if (source.contact_force_workspace_ == nullptr ||
        destination.contact_force_workspace_ == nullptr) {
        if (source.contact_force_workspace_ == nullptr &&
            destination.contact_force_workspace_ == nullptr) {
            return;
        }
        Reject("exact wheel-rail cache seed contexts disagree about contact "
               "workspace ownership");
    }
    forces::internal::SeedExactWheelRailContactEvaluationCaches(
        *source.contact_force_workspace_,
        *destination.contact_force_workspace_);
}

const Eigen::VectorXd& SystemRuntimeContext::generalized_positions() const {
    return multibody_context_->generalized_positions();
}

const Eigen::VectorXd& SystemRuntimeContext::generalized_velocities() const {
    return multibody_context_->generalized_velocities();
}

const multibody_model::MultibodyModel& MultibodyComponentView::model() const {
    return *model_;
}

multibody_model::MultibodyEvaluationContext& MultibodyComponentView::context()
    const {
    return *context_;
}

multibody_model::ForwardDynamicsWorkspace&
MultibodyComponentView::forward_dynamics_workspace() const {
    return *forward_dynamics_workspace_;
}

SystemInstance::SystemInstance(const SystemAssemblyDescription& description)
    : identity_(NextSystemIdentity()),
      multibody_model_(&description.multibody_model()),
      generalized_position_count_(description.generalized_position_count()),
      generalized_velocity_count_(description.generalized_velocity_count()),
      internal_state_layout_(description.internal_state_layout()),
      nominal_force_component_count_(
          description.nominal_force_component_count()),
      force_plans_(description.force_plans()),
      constraints_(description.constraints()),
      body_wrench_layout_(description.body_wrench_layout()),
      held_active_torque_count_(description.held_active_torque_count()) {}

MultibodyComponentIndex SystemInstance::multibody_component() const {
    return MultibodyComponentIndex(identity_, 0);
}

SystemContinuousStateRange SystemInstance::generalized_positions_state_range()
    const {
    return SystemContinuousStateRange(0, generalized_position_count_);
}

SystemContinuousStateRange SystemInstance::generalized_velocities_state_range()
    const {
    return SystemContinuousStateRange(generalized_position_count_,
                                      generalized_velocity_count_);
}

SystemContinuousStateRange
SystemInstance::series_spring_damper_force_state_range() const {
    const auto slice = internal_state_layout_.series_force;
    return {internal_state_range().start() + slice.start, slice.size};
}

SystemContinuousStateRange SystemInstance::tyre_lateral_force_state_range() const {
    const auto slice = internal_state_layout_.tyre_lateral_force;
    return {internal_state_range().start() + slice.start, slice.size};
}

SystemContinuousStateRange SystemInstance::internal_state_range() const {
    return {generalized_position_count_ + generalized_velocity_count_, internal_state_layout_.size()};
}

TranslationalSpringDamperIndex
SystemInstance::GetTranslationalSpringDamperIndexByName(
    std::string_view name) const {
    if (force_plans_.vehicle == nullptr) {
        Reject("this system has no vehicle force plan, so it has no "
               "translational spring-damper named slots");
    }
    return TranslationalSpringDamperIndex(
        identity_, force_plans_.vehicle->FindTranslationalSpringDamperOrdinal(name));
}

PointToPointHystereticSpringIndex
SystemInstance::GetPointToPointHystereticSpringIndexByName(
    std::string_view name) const {
    if (force_plans_.vehicle == nullptr) {
        Reject("this system has no vehicle force plan, so it has no "
               "point-to-point hysteretic spring named slots");
    }
    return PointToPointHystereticSpringIndex(
        identity_, force_plans_.vehicle->FindPointToPointHystereticSpringOrdinal(name));
}

SeriesSpringViscousDamperIndex
SystemInstance::GetSeriesSpringViscousDamperIndexByName(
    std::string_view name) const {
    if (force_plans_.vehicle == nullptr) {
        Reject("this system has no vehicle force plan, so it has no series "
               "spring-viscous damper named slots");
    }
    return SeriesSpringViscousDamperIndex(
        identity_, force_plans_.vehicle->FindSeriesSpringViscousDamperOrdinal(name));
}

PointToPointSeriesSpringBilinearDamperIndex
SystemInstance::GetPointToPointSeriesSpringBilinearDamperIndexByName(
    std::string_view name) const {
    if (force_plans_.vehicle == nullptr) {
        Reject("this system has no vehicle force plan, so it has no "
               "point-to-point series spring-bilinear damper named slots");
    }
    return PointToPointSeriesSpringBilinearDamperIndex(
        identity_,
        force_plans_.vehicle->FindPointToPointSeriesSpringBilinearDamperOrdinal(name));
}

SystemContinuousStateRange
SystemInstance::series_spring_damper_force_state_range(
    SeriesSpringViscousDamperIndex element) const {
    if (element.system_identity_ != identity_ || force_plans_.vehicle == nullptr ||
        element.ordinal_ < 0 ||
        element.ordinal_ >= force_plans_.vehicle->series_spring_viscous_damper_count()) {
        Reject("the series spring-viscous damper index belongs to a different "
               "system or names no element of this system");
    }
    return SystemContinuousStateRange(
        series_spring_damper_force_state_range().start() + element.ordinal_,
        1);
}

SystemContinuousStateRange
SystemInstance::series_spring_damper_force_state_range(
    PointToPointSeriesSpringBilinearDamperIndex element) const {
    if (element.system_identity_ != identity_ || force_plans_.vehicle == nullptr ||
        element.ordinal_ < 0 ||
        element.ordinal_ >=
            force_plans_.vehicle->point_to_point_series_spring_bilinear_damper_count()) {
        Reject("the point-to-point series spring-bilinear damper index belongs "
               "to a different system or names no element of this system");
    }
    return SystemContinuousStateRange(
        series_spring_damper_force_state_range().start() +
            force_plans_.vehicle->series_spring_viscous_damper_count() +
            element.ordinal_,
        1);
}

int SystemInstance::continuous_state_size() const {
    return generalized_position_count_ + generalized_velocity_count_ +
           internal_state_layout_.size();
}

std::unique_ptr<SystemRuntimeContext>
SystemInstance::CreateDefaultRuntimeContext(double initial_time_seconds) const {
    const auto* contact = force_plans_.wheel_rail;
    return CreateRuntimeContext(
        initial_time_seconds,
        contact != nullptr ? contact->CreateWorkspace() : nullptr);
}

std::unique_ptr<SystemRuntimeContext>
SystemInstance::CreateFiniteDifferenceRuntimeContext(
    double initial_time_seconds) const {
    const auto* contact = force_plans_.wheel_rail;
    return CreateRuntimeContext(
        initial_time_seconds,
        contact != nullptr ? contact->CreateFiniteDifferenceWorkspace() : nullptr);
}

bool SystemInstance::uses_distinct_finite_difference_method() const {
    const auto* contact = force_plans_.wheel_rail;
    return contact != nullptr && contact->uses_distinct_finite_difference_method();
}

std::unique_ptr<SystemRuntimeContext> SystemInstance::CreateRuntimeContext(
    double initial_time_seconds,
    std::unique_ptr<forces::WheelRailContactForceWorkspace>
        contact_force_workspace) const {
    if (!std::isfinite(initial_time_seconds)) {
        Reject("the initial time must be finite");
    }
    return std::unique_ptr<SystemRuntimeContext>(new SystemRuntimeContext(
        identity_, *multibody_model_, initial_time_seconds,
        internal_state_layout_, nominal_force_component_count_,
        held_active_torque_count_, body_wrench_layout_.size(), force_plans_.wheel_rail,
        std::move(contact_force_workspace), constraints_));
}

void SystemInstance::CopyContinuousState(
    const SystemRuntimeContext& context,
    Eigen::Ref<Eigen::VectorXd> output) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (output.size() != continuous_state_size()) {
        Reject("the continuous-state output has " +
               std::to_string(output.size()) + " entries, but this system has " +
               std::to_string(continuous_state_size()) +
               "; nothing was written");
    }
    output.segment(0, generalized_position_count_) =
        context.generalized_positions();
    output.segment(generalized_position_count_, generalized_velocity_count_) =
        context.generalized_velocities();
    output.tail(internal_state_layout_.size()) = context.internal_state_;
}

void SystemInstance::SetContinuousState(
    SystemRuntimeContext& context,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state) const {
    SetTimeAndContinuousState(context, context.time_seconds_, continuous_state);
}

void SystemInstance::SetTimeAndContinuousState(
    SystemRuntimeContext& context, double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (!std::isfinite(time_seconds)) {
        Reject("the time must be finite; nothing was written");
    }
    if (continuous_state.size() != continuous_state_size()) {
        Reject("the continuous-state input has " +
               std::to_string(continuous_state.size()) +
               " entries, but this system has " +
               std::to_string(continuous_state_size()) +
               "; nothing was written");
    }
    // The force state is checked before the model is asked to write anything.
    // The model validates and refuses atomically on its own account, so once
    // both checks have passed neither write can leave the other half stale.
    const auto internal_state = continuous_state.tail(internal_state_layout_.size());
    if (!internal_state.allFinite()) {
        Reject("an internal force state entry is not finite; nothing was written");
    }
    multibody_model_->SetGeneralizedState(
        context.multibody_context_.get(),
        continuous_state.segment(0, generalized_position_count_),
        continuous_state.segment(generalized_position_count_,
                                 generalized_velocity_count_));
    context.internal_state_ = internal_state;
    context.time_seconds_ = time_seconds;
}

void SystemInstance::SetTimeContinuousStateAndWheelRailProjectionHints(
    SystemRuntimeContext& context, double time_seconds,
    const Eigen::Ref<const Eigen::VectorXd>& continuous_state,
    std::span<const double> projection_station_hints_meters) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    const std::size_t expected_count =
        force_plans_.wheel_rail != nullptr
            ? static_cast<std::size_t>(force_plans_.wheel_rail->carrier_count())
            : 0U;
    if (projection_station_hints_meters.size() != expected_count) {
        Reject("the wheel-rail projection history has " +
               std::to_string(projection_station_hints_meters.size()) +
               " entries, but this system has " +
               std::to_string(expected_count) +
               " contact carriers; nothing was written");
    }
    for (double hint : projection_station_hints_meters) {
        if (!std::isfinite(hint)) {
            Reject("a wheel-rail projection-station hint is not finite; "
                   "nothing was written");
        }
    }

    SetTimeAndContinuousState(context, time_seconds, continuous_state);
    std::copy(projection_station_hints_meters.begin(),
              projection_station_hints_meters.end(),
              context.wheel_rail_projection_station_hints_meters_.begin());
}

void SystemInstance::UpdateWheelRailProjectionStationHints(
    SystemRuntimeContext& context) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (force_plans_.wheel_rail == nullptr) {
        return;
    }
    force_plans_.wheel_rail->CalcProjectionStationHints(
        *context.multibody_context_, *context.contact_force_workspace_,
        context.wheel_rail_projection_station_hints_meters_,
        context.wheel_rail_projection_station_hints_meters_);
}

void SystemInstance::RequireNominalForceOfThisSystem(
    const SystemRuntimeContext& context, internal::SystemIdentity element_identity,
    bool finite) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (element_identity != identity_) {
        Reject("the index of the preloaded element belongs to a different "
               "system; nothing was written");
    }
    if (!finite) {
        Reject("a nominal force must be finite; nothing was written");
    }
}

void SystemInstance::SetNominalForce(
    SystemRuntimeContext& context, TranslationalSpringDamperIndex element,
    const Eigen::Vector3d&
        nominal_force_on_reference_end_in_reference_frame_newtons) const {
    RequireNominalForceOfThisSystem(
        context, element.system_identity_,
        nominal_force_on_reference_end_in_reference_frame_newtons.allFinite());
    context.nominal_forces_.segment<3>(3 * element.ordinal_) =
        nominal_force_on_reference_end_in_reference_frame_newtons;
}

void SystemInstance::SetNominalForce(SystemRuntimeContext& context,
                                     PointToPointHystereticSpringIndex element,
                                     double nominal_axial_force_newtons) const {
    RequireNominalForceOfThisSystem(context, element.system_identity_,
                                    std::isfinite(nominal_axial_force_newtons));
    context.nominal_forces_[force_plans_.vehicle->hysteretic_spring_nominal_force_component(
        element.ordinal_)] = nominal_axial_force_newtons;
}

void SystemInstance::SetNominalRailOffsets(
    SystemRuntimeContext& context, std::span<const double> offsets_meters) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (offsets_meters.size() != context.nominal_rail_offsets_meters_.size()) {
        Reject("the nominal rail offsets number " +
               std::to_string(offsets_meters.size()) + ", but this system has " +
               std::to_string(context.nominal_rail_offsets_meters_.size()) +
               " wheel-rail interfaces; nothing was written");
    }
    for (double offset : offsets_meters) {
        if (!std::isfinite(offset)) {
            Reject("a nominal rail offset must be finite; nothing was written");
        }
    }
    std::copy(offsets_meters.begin(), offsets_meters.end(),
              context.nominal_rail_offsets_meters_.begin());
}

void SystemInstance::CalibrateNominalRailOffsets(
    SystemRuntimeContext& context,
    std::span<const double> target_vertical_support_forces_newtons) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (force_plans_.wheel_rail == nullptr) {
        Reject("this system has no wheel-rail contact plan to calibrate");
    }
    const auto offsets = force_plans_.wheel_rail->CalcNominalRailOffsets(
        *context.multibody_context_, *context.contact_force_workspace_,
        context.wheel_rail_projection_station_hints_meters_,
        target_vertical_support_forces_newtons);
    SetNominalRailOffsets(context, offsets);
}

void SystemInstance::CalcWheelRailContactObservations(
    SystemRuntimeContext& context,
    std::span<forces::WheelRailContactInterfaceObservation> interface_observations,
    std::span<forces::WheelRailContactSolverObservation> solver_observations) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (force_plans_.wheel_rail == nullptr) {
        Reject("this system has no wheel-rail contact plan to observe");
    }
    const BodyWrenchSlice slice = body_wrench_layout_.wheel_rail;
    force_plans_.wheel_rail->CalcAppliedForcesAndObservations(
        *context.multibody_context_, *context.contact_force_workspace_,
        context.wheel_rail_projection_station_hints_meters_,
        context.nominal_rail_offsets_meters_,
        std::span(context.body_wrenches_)
            .subspan(static_cast<std::size_t>(slice.start), static_cast<std::size_t>(slice.size)),
        interface_observations, solver_observations);
}

void SystemInstance::TimeWheelRailContact(SystemRuntimeContext& context, bool timed) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    context.wheel_rail_contact_is_timed_ = timed;
}

void SystemInstance::SetHeldInputs(SystemRuntimeContext& context,
                                   HeldInputUpdate update) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (update.torques_newton_metres) {
        const auto torques = *update.torques_newton_metres;
        if (torques.size() != static_cast<std::size_t>(held_active_torque_count_)) {
            Reject("the held torque input has " + std::to_string(torques.size()) +
                   " entries, but this system has " +
                   std::to_string(held_active_torque_count_) + " torque channels");
        }
        for (double torque : torques) {
            if (!std::isfinite(torque)) {
                Reject("a held torque is not finite");
            }
        }
    }
    // The model validates the entire angle group before changing any frame.
    if (update.angles_radians) {
        multibody_model_->SetFrameAngles(context.multibody_context_.get(),
                                         *update.angles_radians);
        std::copy(update.angles_radians->begin(), update.angles_radians->end(),
                  context.held_inputs_.angles_radians.begin());
    }
    if (update.torques_newton_metres) {
        std::copy(update.torques_newton_metres->begin(),
                  update.torques_newton_metres->end(),
                  context.held_inputs_.torques_newton_metres.begin());
    }
}

void SystemInstance::CopyContextLocalData(
    const SystemRuntimeContext& source,
    SystemRuntimeContext& destination) const {
    if (source.issuer_ != identity_ || destination.issuer_ != identity_) {
        Reject("both runtime contexts must belong to this system before "
               "context-local data can be copied; nothing was written");
    }
    multibody_model_->CopyJointDampingParameters(
        *source.multibody_context_, destination.multibody_context_.get());
    if (constraints_ != nullptr)
        destination.constraint_workspace_->ShareStartFrom(*source.constraint_workspace_);
    destination.nominal_forces_ = source.nominal_forces_;
    destination.nominal_rail_offsets_meters_ = source.nominal_rail_offsets_meters_;
    const auto& inputs = source.held_inputs();
    SetHeldInputs(destination, {
        .angles_radians = std::span(inputs.angles_radians.data(), inputs.angles_radians.size()),
        .torques_newton_metres = std::span(inputs.torques_newton_metres.data(),
                                           inputs.torques_newton_metres.size())});
}

MultibodyComponentView SystemInstance::GetMultibodyComponentView(
    SystemRuntimeContext& context, MultibodyComponentIndex component) const {
    if (context.issuer_ != identity_) {
        Reject("the runtime context belongs to a different system");
    }
    if (component.system_identity_ != identity_ || component.ordinal_ != 0) {
        Reject("the multibody component index belongs to a different system");
    }
    return MultibodyComponentView(*multibody_model_,
                                  *context.multibody_context_,
                                  *context.forward_dynamics_workspace_,
                                  context.constraint_workspace_.get());
}

}  // namespace orvd::system_assembly
