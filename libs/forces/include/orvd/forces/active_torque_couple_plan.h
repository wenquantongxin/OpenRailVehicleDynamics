#pragma once

/// @file
/// Named active torque couples between rigid bodies.

#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/forces/active_torque_couple_definition.h"
#include "orvd/multibody_model/multibody_applied_forces.h"
#include "orvd/multibody_model/multibody_model.h"

namespace orvd::forces {

/// A frozen, model-bound set of active torque couples.
///
/// Construction resolves every body name.  Evaluation performs no name lookup,
/// allocation, limiting or control update: it converts the already-conditioned
/// held torque of each channel into a pair of body wrenches.
class ActiveTorqueCouplePlan {
   public:
    ActiveTorqueCouplePlan(
        const multibody_model::MultibodyModel& model,
        std::vector<ActiveTorqueCoupleDefinition> definitions);
    ActiveTorqueCouplePlan(
        multibody_model::MultibodyModel&&,
        std::vector<ActiveTorqueCoupleDefinition>) = delete;
    ActiveTorqueCouplePlan(
        const multibody_model::MultibodyModel&&,
        std::vector<ActiveTorqueCoupleDefinition>) = delete;

    ActiveTorqueCouplePlan(const ActiveTorqueCouplePlan&) = delete;
    ActiveTorqueCouplePlan& operator=(const ActiveTorqueCouplePlan&) = delete;
    ActiveTorqueCouplePlan(ActiveTorqueCouplePlan&&) = delete;
    ActiveTorqueCouplePlan& operator=(ActiveTorqueCouplePlan&&) = delete;

    [[nodiscard]] const multibody_model::MultibodyModel& model() const {
        return *model_;
    }
    [[nodiscard]] int channel_count() const {
        return static_cast<int>(bindings_.size());
    }
    [[nodiscard]] int body_wrench_count() const { return 2 * channel_count(); }

    /// Setup-time identity accessors. Evaluation remains ordinal-only.
    [[nodiscard]] std::string_view channel_name(int index) const;
    [[nodiscard]] std::string_view axis_provider_body_name(int index) const;
    [[nodiscard]] std::string_view driven_body_name(int index) const;
    [[nodiscard]] std::string_view reaction_body_name(int index) const;

    /// Writes two pure-moment body wrenches per channel.
    ///
    /// Every size and finiteness check precedes every output write.  A positive
    /// scalar produces +tau about the provider body's world-expressed +Y axis
    /// on the driven body and -tau about that same axis on the reaction body.
    void CalcAppliedForces(
        const multibody_model::MultibodyEvaluationContext& context,
        std::span<const double> held_torques_newton_metres,
        std::span<multibody_model::AppliedBodyWrench> body_wrenches) const;

   private:
    struct Binding {
        std::string channel_name;
        std::string axis_provider_body_name;
        std::string driven_body_name;
        std::string reaction_body_name;
        multibody_model::RigidBodyHandle axis_provider_body;
        multibody_model::RigidBodyHandle driven_body;
        multibody_model::RigidBodyHandle reaction_body;
    };

    [[nodiscard]] const Binding& binding(int index) const;

    const multibody_model::MultibodyModel* model_;
    std::vector<Binding> bindings_;
};

}  // namespace orvd::forces
