#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/integrators/continuous_state_advancer.h"
#include "orvd/integrators/mechanical_integration_configuration.h"

namespace orvd::integrators {

namespace method_words {
inline constexpr std::string_view kCvodeBdf2 = "cvode_bdf2";
inline constexpr std::string_view kCvodeBdf5 = "cvode_bdf5";
inline constexpr std::string_view kRadau5 = "radau5";
inline constexpr std::string_view kNewmark = "newmark";
inline constexpr std::string_view kZhai = "zhai";
}  // namespace method_words

inline constexpr std::size_t kDefaultMaximumInternalStepsPerAdvance = 1'000'000;

// Sets the perturbation of each state component for the finite-difference Jacobian.
// CVODE's lower bound depends on the step size and derivative. Near equilibrium
// it can be so small that roundoff masks the response and distorts the Jacobian.
// The alternative uses the absolute-to-relative tolerance ratio as the scale near zero.
// C++ defaults to CVODE's formula to preserve existing vehicle step sequences.
enum class BdfJacobianIncrementRule { kCvode, kToleranceRatio };

struct CvodeBdf2Configuration final {
    ContinuousStateErrorTolerances tolerances;
    BdfJacobianIncrementRule jacobian_increment_rule{BdfJacobianIncrementRule::kCvode};
    /// 0 always recomputes. 1 allows the first request after an explicit
    /// held-torque tick to borrow a Jacobian computed in the preceding tick.
    int maximum_jacobian_reuse_control_ticks{0};
};
struct CvodeBdf5Configuration final {
    ContinuousStateErrorTolerances tolerances;
    BdfJacobianIncrementRule jacobian_increment_rule{BdfJacobianIncrementRule::kCvode};
};
struct Radau5Configuration final {
    ContinuousStateErrorTolerances tolerances;
};

void RequireValidRadau5Tolerances(const ContinuousStateErrorTolerances& tolerances);

using SystemIntegrationMethodConfiguration =
    std::variant<CvodeBdf2Configuration, CvodeBdf5Configuration,
                 Radau5Configuration, NewmarkConfiguration, ZhaiConfiguration>;

/// Owns a complete method recipe. Applications explicitly choose the method;
/// an observation clock never supplies a mechanical method's step size.
struct SystemIntegrationConfiguration final {
    explicit SystemIntegrationConfiguration(
        SystemIntegrationMethodConfiguration selected_method,
        std::size_t step_budget = kDefaultMaximumInternalStepsPerAdvance)
        : method(std::move(selected_method)),
          maximum_internal_steps_per_advance(step_budget) {}

    SystemIntegrationMethodConfiguration method;
    /// Maximum successful internal steps in one public advance; must be positive.
    std::size_t maximum_internal_steps_per_advance;
    /// Whether the advances time their wheel-rail contact evaluations and the
    /// columns of the parallel finite-difference Jacobian. Not unless asked:
    /// reading the clock shows in the time of a fast contact theory.
    bool times_wheel_rail_contact{false};
};

struct EffectiveBdfSettings final {
    int maximum_bdf_order;
    BdfJacobianIncrementRule jacobian_increment_rule;
    double relative_tolerance;
    Eigen::VectorXd component_absolute_tolerances;
    long int linear_setup_frequency;
    long int jacobian_evaluation_frequency;
    std::size_t maximum_steps_per_cvode_call;
    bool stability_limit_detection;
    struct Projection final {
        bool project_error_estimate;
        double minimum_step_seconds;
    };
    std::optional<Projection> projection;
    std::optional<std::string> sundials_version;
    int maximum_jacobian_reuse_control_ticks{};
};

struct EffectiveRadau5Settings final {
    ContinuousStateErrorTolerances tolerances;
    bool corrects_step_ends;
    /// Derived with the core's transformation, not read back from the core.
    struct Derived final {
        double relative_tolerance;
        Eigen::VectorXd component_absolute_tolerances;
        double newton_tolerance;
    } derived;
};

struct EffectiveNewmarkSettings final {
    double nominal_step_size_seconds;
    ExpandedNewmarkNewtonSettings nonlinear_solver;
};

using EffectiveMethodSettings = std::variant<EffectiveBdfSettings, EffectiveRadau5Settings,
                                             EffectiveNewmarkSettings, ZhaiConfiguration>;

/// Current settings of a constructed advancer. Component tolerances follow the
/// continuous state order. Newton scales refer to the last successful initialization.
struct EffectiveIntegrationSettings final {
    std::string_view method_identifier;
    std::size_t maximum_internal_steps_per_advance;
    EffectiveMethodSettings method;
};

/// What the advances of an integration that times its wheel-rail contact have
/// measured. An evaluation counts from entry to return or failure. Wall seconds
/// are those of the advancing thread. Worker seconds add up what workers took
/// that ran at the same time: they are no wall time.
struct WheelRailContactTimings final {
    /// The contact evaluations on the trial context.
    double trial_context_wheel_rail_contact_wall_seconds{};

    /// The columns of the parallel finite-difference Jacobian: the batches,
    /// the columns on their workers, and the contact evaluations within those
    /// columns.
    struct ParallelJacobian final {
        double columns_wall_seconds{};
        double columns_worker_seconds{};
        double wheel_rail_contact_worker_seconds{};

        /// The baselines the columns were differenced from, and the contact
        /// evaluations within them. They come before the columns of their
        /// Jacobian and are no part of the seconds above.
        struct Baseline final {
            double wall_seconds{};
            double wheel_rail_contact_wall_seconds{};
        };
        /// Absent where the columns are differenced from the integrator's own
        /// derivative, as they are unless the contact theory solves for finite
        /// differences by a method of its own.
        std::optional<Baseline> baseline{};
    };
    /// Absent where the method has no such Jacobian: what the contact costs its
    /// Jacobian then lies within the trial context's seconds.
    std::optional<ParallelJacobian> parallel_jacobian;
};

}  // namespace orvd::integrators
