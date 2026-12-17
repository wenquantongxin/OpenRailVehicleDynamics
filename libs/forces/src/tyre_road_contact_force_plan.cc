#include "orvd/forces/tyre_road_contact_force_plan.h"

#include <algorithm>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "orvd/multibody_model/multibody_model.h"

namespace orvd::forces {

TyreRoadContactForcePlan::TyreRoadContactForcePlan(
    std::reference_wrapper<const multibody_model::MultibodyModel> model,
    std::vector<TyreRoadContactDefinition> declarations)
    : model_(model.get()) {
    std::unordered_set<std::string> names;
    tyres_.reserve(declarations.size());
    for (auto& tyre : declarations) {
        if (tyre.name.empty() || !names.insert(tyre.name).second)
            throw std::invalid_argument("tyre road contact: expected a unique, nonempty tyre name, got '" +
                                        tyre.name + "'");
        if (!(tyre.longitudinal_friction > 0.0 && tyre.lateral_friction > 0.0))
            throw std::invalid_argument("tyre '" + tyre.name + "': road friction coefficients must be positive");
        try {
            tyre_road_contact::RequireValidFe253Parameters(tyre.parameters);
        } catch (const std::invalid_argument& error) {
            throw std::invalid_argument("tyre '" + tyre.name + "': " + error.what());
        }
        const auto wheel = model_.GetRigidBodyByName(tyre.wheel_body_name);
        tyres_.push_back({std::move(tyre), wheel});
    }
}

std::string_view TyreRoadContactForcePlan::tyre_name(int index) const {
    return tyres_.at(static_cast<std::size_t>(index)).declaration.name;
}

int TyreRoadContactForcePlan::tyre_index(std::string_view name) const {
    const auto found = std::ranges::find_if(tyres_, [&](const Binding& tyre) {
        return tyre.declaration.name == name;
    });
    if (found == tyres_.end())
        throw std::invalid_argument("no tyre road contact named '" + std::string(name) + "'");
    return static_cast<int>(found - tyres_.begin());
}

tyre_road_contact::Fe253ContactResult TyreRoadContactForcePlan::Evaluate(
    const Binding& tyre, const multibody_model::MultibodyEvaluationContext& context,
    double lateral_force_newtons) const {
    const auto pose = model_.CalcPoseInWorld(context, tyre.wheel);
    const auto velocity = model_.CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
        context, tyre.wheel);
    const tyre_road_contact::Fe253WheelMotion motion{
        pose.translation(), velocity.translational_velocity_at_frame_origin_meters_per_second(),
        velocity.angular_velocity_radians_per_second(), pose.rotation().col(1)};
    try {
        return tyre_road_contact::CalcFe253Contact(
            tyre.declaration.parameters, tyre.declaration.longitudinal_friction,
            tyre.declaration.lateral_friction, motion, -Eigen::Vector3d::UnitZ(), lateral_force_newtons);
    } catch (const std::invalid_argument& error) {
        throw std::invalid_argument("tyre '" + tyre.declaration.name + "': " + error.what());
    }
}

void TyreRoadContactForcePlan::CalcAppliedForces(
    const multibody_model::MultibodyEvaluationContext& context,
    const Eigen::Ref<const Eigen::VectorXd>& lateral_forces,
    std::span<multibody_model::AppliedBodyWrench> wrenches,
    Eigen::Ref<Eigen::VectorXd> lateral_force_derivatives) const {
    if (lateral_forces.size() != tyre_count() || lateral_force_derivatives.size() != tyre_count() ||
        wrenches.size() != tyres_.size())
        throw std::invalid_argument("tyre road contact: expected one state, derivative and wrench per tyre");
    for (int i = 0; i < tyre_count(); ++i) {
        const auto& tyre = tyres_[i];
        const auto result = Evaluate(tyre, context, lateral_forces[i]);
        lateral_force_derivatives[i] = result.lateral_force_rate_newtons_per_second;
        wrenches[i] = {tyre.wheel, Eigen::Vector3d::Zero(), model_.world_frame(),
                       result.moment_on_wheel_at_center_world_newton_meters, result.force_on_wheel_world_newtons};
    }
}

Eigen::VectorXd TyreRoadContactForcePlan::CalcSteadyLateralForces(
    const multibody_model::MultibodyEvaluationContext& context) const {
    Eigen::VectorXd forces(tyre_count());
    for (int i = 0; i < tyre_count(); ++i)
        forces[i] = Evaluate(tyres_[i], context, 0.0).steady.lateral_force_newtons;
    return forces;
}

void TyreRoadContactForcePlan::CalcObservations(
    const multibody_model::MultibodyEvaluationContext& context,
    const Eigen::Ref<const Eigen::VectorXd>& lateral_forces,
    std::span<TyreRoadContactObservation> observations) const {
    if (lateral_forces.size() != tyre_count() || observations.size() != tyres_.size())
        throw std::invalid_argument("tyre road contact: expected one state and observation per tyre");
    for (int i = 0; i < tyre_count(); ++i) {
        const auto result = Evaluate(tyres_[i], context, lateral_forces[i]);
        observations[i] = {result.normal_force_newtons, result.steady.longitudinal_force_newtons,
                           result.steady.longitudinal_slip, result.steady.sideslip_tangent,
                           result.travel_angle_radians, result.spin_radians_per_second};
    }
}

}  // namespace orvd::forces
