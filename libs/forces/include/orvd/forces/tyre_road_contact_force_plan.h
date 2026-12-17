#pragma once

#include <functional>
#include <span>
#include <string_view>
#include <vector>

#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/forces/tyre_road_contact_definition.h"

namespace orvd::multibody_model {
class MultibodyModel;
class MultibodyEvaluationContext;
}

namespace orvd::forces {

// Resolved in the tyre's forward, leftward and upward axes. The seventh
// observation, the relaxed leftward force in N, is the continuous state itself.
struct TyreRoadContactObservation {
    double normal_force_newtons;
    double longitudinal_force_newtons;
    double longitudinal_slip;
    double sideslip_tangent;
    double travel_angle_radians;
    double spin_radians_per_second;
};

class TyreRoadContactForcePlan {
   public:
    TyreRoadContactForcePlan(std::reference_wrapper<const multibody_model::MultibodyModel> model,
                             std::vector<TyreRoadContactDefinition> declarations);

    TyreRoadContactForcePlan(const TyreRoadContactForcePlan&) = delete;
    TyreRoadContactForcePlan& operator=(const TyreRoadContactForcePlan&) = delete;

    [[nodiscard]] const multibody_model::MultibodyModel& model() const { return model_; }
    [[nodiscard]] int tyre_count() const { return static_cast<int>(tyres_.size()); }
    [[nodiscard]] int body_wrench_count() const { return tyre_count(); }
    [[nodiscard]] std::string_view tyre_name(int index) const;
    [[nodiscard]] int tyre_index(std::string_view name) const;

    void CalcAppliedForces(const multibody_model::MultibodyEvaluationContext& context,
                           const Eigen::Ref<const Eigen::VectorXd>& lateral_forces,
                           std::span<multibody_model::AppliedBodyWrench> wrenches,
                           Eigen::Ref<Eigen::VectorXd> lateral_force_derivatives) const;
    // What the lateral forces settle at while the wheels go on moving as they do.
    [[nodiscard]] Eigen::VectorXd CalcSteadyLateralForces(
        const multibody_model::MultibodyEvaluationContext& context) const;
    void CalcObservations(const multibody_model::MultibodyEvaluationContext& context,
                          const Eigen::Ref<const Eigen::VectorXd>& lateral_forces,
                          std::span<TyreRoadContactObservation> observations) const;

   private:
    struct Binding {
        TyreRoadContactDefinition declaration;
        multibody_model::RigidBodyHandle wheel;
    };

    [[nodiscard]] tyre_road_contact::Fe253ContactResult Evaluate(
        const Binding& tyre, const multibody_model::MultibodyEvaluationContext& context,
        double lateral_force_newtons) const;

    const multibody_model::MultibodyModel& model_;
    std::vector<Binding> tyres_;
};

}  // namespace orvd::forces
