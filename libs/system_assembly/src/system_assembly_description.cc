#include "orvd/system_assembly/system_assembly_description.h"

#include <stdexcept>

#include "orvd/forces/active_torque_couple_plan.h"
#include "orvd/forces/tyre_road_contact_force_plan.h"
#include "orvd/forces/vehicle_force_plan.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/multibody_constraints/multibody_constraints.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::system_assembly {

SystemAssemblyDescription::SystemAssemblyDescription(
    std::reference_wrapper<const multibody_model::MultibodyModel> model,
    SystemForcePlans plans, const multibody_constraints::MultibodyConstraints* constraints)
    : model_(model.get()), force_plans_(plans), constraints_(constraints) {
    if (!model_.is_finalized()) {
        throw std::logic_error(
            "SystemAssemblyDescription requires a finalized multibody model");
    }

    int offset = 0;
    const auto slice = [&](const auto* plan) -> BodyWrenchSlice {
        if (plan == nullptr) return {offset, 0};
        if (&plan->model() != &model_) {
            throw std::invalid_argument(
                "SystemAssemblyDescription: the force plan was compiled against a "
                "different multibody model");
        }
        const BodyWrenchSlice range{offset, plan->body_wrench_count()};
        offset += range.size;
        return range;
    };
    body_wrench_layout_ = {slice(plans.vehicle), slice(plans.wheel_rail),
                           slice(plans.active_torque), slice(plans.tyre_road)};
    if (constraints_ != nullptr && &constraints_->model() != &model_) {
        throw std::invalid_argument(
            "SystemAssemblyDescription: the constraints were stated for a different "
            "multibody model");
    }
    internal_state_layout_.series_force = {
        0, plans.vehicle ? plans.vehicle->series_spring_damper_force_state_count() : 0};
    internal_state_layout_.tyre_lateral_force = {
        internal_state_layout_.series_force.end(), plans.tyre_road ? plans.tyre_road->tyre_count() : 0};
}

const multibody_model::MultibodyModel&
SystemAssemblyDescription::multibody_model() const {
    return model_;
}

int SystemAssemblyDescription::generalized_position_count() const {
    return model_.num_generalized_positions();
}

int SystemAssemblyDescription::generalized_velocity_count() const {
    return model_.num_generalized_velocities();
}

int SystemAssemblyDescription::nominal_force_component_count() const {
    return force_plans_.vehicle ? force_plans_.vehicle->nominal_force_component_count() : 0;
}

int SystemAssemblyDescription::held_active_torque_count() const {
    return force_plans_.active_torque ? force_plans_.active_torque->channel_count() : 0;
}

int SystemAssemblyDescription::state_time_derivative_size() const {
    return generalized_position_count() + generalized_velocity_count() +
           internal_state_layout_.size();
}

}  // namespace orvd::system_assembly
