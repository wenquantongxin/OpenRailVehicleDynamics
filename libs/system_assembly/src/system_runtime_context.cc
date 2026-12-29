#include "orvd/system_assembly/system_runtime_context.h"

#include <cstddef>
#include <stdexcept>
#include <utility>

#include "evaluation_worker_count.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/forward_dynamics_workspace.h"
#include "orvd/multibody_model/multibody_evaluation_context.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::system_assembly {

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
      internal_state_derivatives_(Eigen::VectorXd::Zero(internal_state_layout.size())),
      multibody_state_time_derivatives_(
          model.num_generalized_positions() +
          model.num_generalized_velocities()) {}

SystemRuntimeContext::~SystemRuntimeContext() = default;

void SystemRuntimeContext::SetCoreCount(std::optional<std::uint64_t> core_count) {
    if (core_count == 0) throw std::invalid_argument("system context: core count must be positive");
    SetAvailableCoreCount(multibody_runtime::internal::AvailableCoreCount(core_count));
}

void SystemRuntimeContext::SetAvailableCoreCount(std::optional<std::uint64_t> core_count) {
    if (contact_force_workspace_) contact_force_workspace_->SetCoreCount(core_count);
    core_count_ = core_count;
}

int SystemRuntimeContext::peak_contact_worker_count() const {
    return contact_force_workspace_ ? contact_force_workspace_->peak_worker_count() : 0;
}

const Eigen::VectorXd& SystemRuntimeContext::generalized_positions() const {
    return multibody_context_->generalized_positions();
}

const Eigen::VectorXd& SystemRuntimeContext::generalized_velocities() const {
    return multibody_context_->generalized_velocities();
}

std::span<const double> SystemRuntimeContext::wheel_rail_projection_station_hints_meters() const {
    if (!contact_force_workspace_) return {};
    return contact_force_workspace_->projection_station_hints_meters();
}

}  // namespace orvd::system_assembly
