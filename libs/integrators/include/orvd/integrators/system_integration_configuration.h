#pragma once

#include <cstddef>
#include <optional>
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
