#pragma once

#include <Eigen/Core>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/forces/vehicle_force_elements.h"
#include "orvd/multibody_model/multibody_model.h"

// The frozen set of force elements one vehicle carries, and the one place they
// are evaluated.
//
// The plan is built once and never changes. It holds names for setup-time slot
// resolution, resolved frame handles and constitutive constants, but no
// reference to the record it was built from: a record that is edited afterwards
// has no way to reach a plan already compiled from it.
//
// The plan is also read-only at evaluation. Everything that varies — the state
// the series elements carry, the nominal forces elements are preloaded with, and
// the wrenches produced — is passed in or out by the caller, so two contexts of
// one system can be evaluated without sharing a buffer. That is why this class
// has no scratch of its own.
//
// Each element is evaluated exactly once per call. Cross-family output order is
// deliberately not a public contract: the only consumer accumulates the whole
// typed plan, and startup lookup resolves names to typed slots rather than to a
// wrench-buffer position.

namespace orvd::system_assembly {
class SystemInstance;
}

namespace orvd::forces {

// The element the plan was validating when it refused the supplied collection.
struct ForceElementValidationError : std::invalid_argument {
    ForceElementValidationError(const std::string& name, const std::string& message)
        : std::invalid_argument(message), element_name(name) {}

    std::string element_name;
};

struct PointToPointLinearSpringDamperObservation {
    double length_meters{0.0};
    double length_rate_meters_per_second{0.0};
    double spring_force_newtons{0.0};
    double damping_force_newtons{0.0};
    double force_newtons{0.0};
};

struct PointToPointHystereticSpringObservation {
    double length_meters{0.0};
    double length_rate_meters_per_second{0.0};
    double spring_force_newtons{0.0};
    double hysteresis_force_newtons{0.0};
    double force_newtons{0.0};
};

struct PointPlaneContactObservation {
    double penetration_meters{0.0};
    double penetration_rate_meters_per_second{0.0};
    double slip_speed_meters_per_second{0.0};
    double normal_force_newtons{0.0};
    double tangential_force_newtons{0.0};
    Eigen::Vector3d force_on_point_in_world_newtons{Eigen::Vector3d::Zero()};
};

struct RevoluteSpringDamperObservation {
    double nominal_angle_radians;
    double nominal_angular_velocity_radians_per_second;
    double additional_torque_newton_metres;
    double torque_newton_metres;
};

struct PrescribedForceObservation {
    double applied_force_newtons;
    Eigen::Vector3d force_on_opposite_in_world_newtons;
    Eigen::Vector3d application_point_in_world_meters;
};

class VehicleForcePlan {
   public:
     // Builds the plan against `model`, which must be finalized and must outlive
     // the plan and every system compiled from it. Every frame handle must
     // belong to that model. Either or both ends may belong to the world.
     //
     // Throws ForceElementValidationError with the element's name if that name is
     // empty or repeated, if a frame handle is foreign or invalid, if the two ends
     // name the same frame, if an algebraic stiffness or damping is negative or
     // not finite, if a series element's stiffness or damping is not positive — a
     // series element with either at zero has no time constant and is not this
     // family — or if stiffness divided by damping is not finite. A clipped
     // damper curve must start at the origin, ascend strictly in velocity and
     // state finite non-negative force.
     // A point-to-point series element requires four finite positive constants,
     // finite stiffness-to-damping ratios and a finite knee velocity.
     // A reference-frame bushing requires three finite non-negative three-axis
     // stiffness and damping vectors.
     // A point-to-point linear spring-damper requires finite positive nominal
     // length and finite non-negative stiffness and damping.
     // A hysteretic spring requires finite positive nominal length and
     // transition speed, finite non-negative stiffness, and ratio in [0, 1].
     // Point-plane contact requires positive normal stiffness, damping transition
     // depth and friction transition speed, and non-negative normal damping and
     // friction coefficient. All five parameters must be finite.
     // A prescribed force requires a finite nonzero direction. Its magnitude,
     // the nominal angle of a revolute spring-damper and its additional torque
     // each take a finite constant or a table of at least two finite samples
     // in strictly increasing time order.
     // The required times within each table must remain distinct on the step clock.
     // Throws std::logic_error if the model is not finalized.
     VehicleForcePlan(const multibody_model::MultibodyModel& model,
                      VehicleForceElementCollection elements);
     VehicleForcePlan(multibody_model::MultibodyModel&&, VehicleForceElementCollection) = delete;
     VehicleForcePlan(const multibody_model::MultibodyModel&&,
                      VehicleForceElementCollection) = delete;

     VehicleForcePlan(const VehicleForcePlan&) = delete;
     VehicleForcePlan& operator=(const VehicleForcePlan&) = delete;
     VehicleForcePlan(VehicleForcePlan&&) = delete;
     VehicleForcePlan& operator=(VehicleForcePlan&&) = delete;

     [[nodiscard]] const multibody_model::MultibodyModel& model() const { return *model_; }

     [[nodiscard]] int translational_spring_damper_count() const {
         return static_cast<int>(elements_.translational_spring_dampers.size());
     }
    [[nodiscard]] int roll_spring_damper_couple_count() const {
        return static_cast<int>(elements_.roll_spring_damper_couples.size());
    }
    [[nodiscard]] int series_spring_viscous_damper_count() const {
        return static_cast<int>(elements_.series_spring_viscous_dampers.size());
    }
    [[nodiscard]] int point_to_point_series_spring_bilinear_damper_count() const {
        return static_cast<int>(
            elements_.point_to_point_series_spring_bilinear_dampers.size());
    }
    [[nodiscard]] int saturated_piecewise_linear_damper_count() const {
        return static_cast<int>(
            elements_.saturated_piecewise_linear_dampers.size());
    }
    [[nodiscard]] int point_to_point_linear_spring_damper_count() const {
        return static_cast<int>(elements_.point_to_point_linear_spring_dampers.size());
    }
    [[nodiscard]] int point_to_point_hysteretic_spring_count() const {
        return static_cast<int>(elements_.point_to_point_hysteretic_springs.size());
    }
    [[nodiscard]] int reference_frame_linear_bushing_count() const {
        return static_cast<int>(
            elements_.reference_frame_linear_bushings.size());
    }
    [[nodiscard]] int point_plane_contact_count() const {
        return static_cast<int>(elements_.point_plane_contacts.size());
    }
    [[nodiscard]] int revolute_spring_damper_count() const {
        return static_cast<int>(elements_.revolute_spring_dampers.size());
    }
    [[nodiscard]] int prescribed_force_count() const {
        return static_cast<int>(elements_.prescribed_forces.size());
    }
    // Sorted, distinct times on the step clock across all force elements.
    [[nodiscard]] std::span<const double> required_step_times_seconds() const {
        return required_step_times_seconds_;
    }
    // Subset at which a commanded rate changes discontinuously across a table end.
    [[nodiscard]] std::span<const double> rate_jump_times_seconds() const {
        return rate_jump_times_seconds_;
    }

    /// One force component of continuous state per series element, and none for
    /// any other family. The number of state components is therefore a property
    /// of which constitutive families the vehicle has, not of its data.
    [[nodiscard]] int series_spring_damper_force_state_count() const {
        return series_spring_viscous_damper_count() +
               point_to_point_series_spring_bilinear_damper_count();
    }

    /// What the series forces settle at while the bodies go on moving as in `context`, in
    /// continuous-state order.
    [[nodiscard]] Eigen::VectorXd CalcSteadySeriesForces(
        const multibody_model::MultibodyEvaluationContext& context) const;

    /// Maps generalized velocities to rates of bilateral elastic deformation
    /// at the current pose. Each positive stiffness contributes one row.
    /// Rows follow translational elements, bushings, linear and hysteretic
    /// line springs, roll couples and revolute springs, in input and axis order.
    /// Series elements use force states (see CalcSteadySeriesForces).
    /// Unilateral contacts contribute no rows. They may open or penetrate further.
    /// Throws std::runtime_error for zero or non-finite length of a line spring
    /// with positive stiffness.
    [[nodiscard]] Eigen::MatrixXd CalcElasticDeformationJacobian(
        const multibody_model::MultibodyEvaluationContext& context) const;

    /// Owner of a series force in continuous-state order.
    [[nodiscard]] std::string_view series_force_name(int state_index) const {
        const auto fixed_axis_count = series_spring_viscous_damper_count();
        if (state_index < fixed_axis_count)
            return elements_.series_spring_viscous_dampers.at(state_index).name;
        const auto& dampers = elements_.point_to_point_series_spring_bilinear_dampers;
        return dampers.at(state_index - fixed_axis_count).name;
    }

    /// The nominal force components: three per translational element, then one
    /// per point-to-point hysteretic spring.
    [[nodiscard]] int nominal_force_component_count() const {
        return hysteretic_spring_nominal_force_component(point_to_point_hysteretic_spring_count());
    }
    [[nodiscard]] int hysteretic_spring_nominal_force_component(int ordinal) const {
        return 3 * translational_spring_damper_count() + ordinal;
    }

    /// One wrench per end carried by a rigid body.
    [[nodiscard]] int body_wrench_count() const { return body_wrench_count_; }

    /// Evaluates every element once against `context`. During integration the
    /// interval start on the step clock selects the side of each rate jump.
    /// Omit it for point values, including the interior slope at either knot.
    ///
    /// `series_forces` holds the current force state of each series element;
    /// fixed-axis linear elements precede point-to-point bilinear elements.
    /// `nominal_forces` holds three components per translational element, in the
    /// element's reference frame, acting on its reference end, and then the
    /// spring force of each point-to-point hysteretic spring at its nominal
    /// length, positive in tension.
    /// Both are read, never written.
    ///
    /// `body_wrenches` receives `body_wrench_count()` entries and
    /// `series_force_derivatives` receives `series_spring_damper_force_state_count()`.
    ///
    /// Throws std::invalid_argument if the context is foreign or any span is
    /// the wrong length; nothing is written in that case.
    /// Throws std::runtime_error if a point-to-point element has zero or
    /// non-finite attachment separation.
    void CalcAppliedForces(
        double time_seconds,
        const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& series_forces,
        const Eigen::Ref<const Eigen::VectorXd>& nominal_forces,
        std::span<multibody_model::AppliedBodyWrench> body_wrenches,
        Eigen::Ref<Eigen::VectorXd> series_force_derivatives,
        std::optional<double> interval_start_seconds = std::nullopt) const;

    /// Names and observations follow this family's input order.
    [[nodiscard]] std::string_view point_to_point_linear_spring_damper_name(int ordinal) const;
    void CalcPointToPointLinearSpringDamperObservations(
        const multibody_model::MultibodyEvaluationContext& context,
        std::span<PointToPointLinearSpringDamperObservation> observations) const;

    [[nodiscard]] std::string_view point_to_point_hysteretic_spring_name(int ordinal) const;
    void CalcPointToPointHystereticSpringObservations(
        const multibody_model::MultibodyEvaluationContext& context,
        const Eigen::Ref<const Eigen::VectorXd>& nominal_forces,
        std::span<PointToPointHystereticSpringObservation> observations) const;

    [[nodiscard]] std::string_view point_plane_contact_name(int ordinal) const;
    void CalcPointPlaneContactObservations(
        const multibody_model::MultibodyEvaluationContext& context,
        std::span<PointPlaneContactObservation> observations) const;

    [[nodiscard]] std::string_view revolute_spring_damper_name(int ordinal) const;
    [[nodiscard]] bool has_revolute_spring_damper_curves() const;
    /// Gives the commands and the signed torque on the child about the joint axis.
    void CalcRevoluteSpringDamperObservations(
        double time_seconds, const multibody_model::MultibodyEvaluationContext& context,
        std::span<RevoluteSpringDamperObservation> observations) const;

    [[nodiscard]] std::string_view prescribed_force_name(int ordinal) const;
    void CalcPrescribedForceObservations(
        double time_seconds, const multibody_model::MultibodyEvaluationContext& context,
        std::span<PrescribedForceObservation> observations) const;

    /// The force a saturated piecewise linear damper produces at one finite
    /// relative velocity. Exposed because it is the whole constitutive content
    /// of that family and a gate has to be able to sample it without an
    /// assembled vehicle around it.
    ///
    /// @throws std::invalid_argument if the raw damper does not satisfy the
    /// same curve contract enforced by the plan constructor, or if the query
    /// velocity is not finite.
    [[nodiscard]] static double SaturatedPiecewiseLinearDamperForce(
        const SaturatedPiecewiseLinearDamper& damper,
        double relative_velocity_meters_per_second);

   private:
    friend class system_assembly::SystemInstance;

    [[nodiscard]] int FindTranslationalSpringDamperOrdinal(
        std::string_view name) const;
    [[nodiscard]] int FindSeriesSpringViscousDamperOrdinal(
        std::string_view name) const;
    [[nodiscard]] int FindPointToPointSeriesSpringBilinearDamperOrdinal(
        std::string_view name) const;
    [[nodiscard]] int FindPointToPointHystereticSpringOrdinal(
        std::string_view name) const;

    struct RevoluteSpringDamperInputs {
        CompiledTimeFunction nominal_angle;
        CompiledTimeFunction additional_torque;
        std::optional<double> first_rate_jump{};
        std::optional<double> last_rate_jump{};
    };
    [[nodiscard]] RevoluteSpringDamperObservation EvaluateRevoluteSpringDamper(
        double time_seconds, const multibody_model::MultibodyEvaluationContext& context,
        std::size_t index, std::optional<double> interval_start_seconds) const;

    const multibody_model::MultibodyModel* model_;
    VehicleForceElementCollection elements_;
    std::vector<RevoluteSpringDamperInputs> revolute_spring_damper_inputs_;
    std::vector<CompiledTimeFunction> prescribed_force_amplitudes_;
    std::vector<double> required_step_times_seconds_;
    std::vector<double> rate_jump_times_seconds_;
    int body_wrench_count_{0};
};

}  // namespace orvd::forces
