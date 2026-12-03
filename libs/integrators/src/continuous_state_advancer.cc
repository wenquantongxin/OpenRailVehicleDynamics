#include "orvd/integrators/continuous_state_advancer.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace orvd::integrators {

ContinuousStateNumericalFailure::ContinuousStateNumericalFailure(
    Reason reason, int backend_code, std::string diagnostic)
    : std::runtime_error(std::move(diagnostic)),
      reason_(reason),
      backend_code_(backend_code) {}

ContinuousStateErrorTolerances::ContinuousStateErrorTolerances(
    double relative_tolerance,
    Eigen::VectorXd component_absolute_tolerances)
    : relative_tolerance_(relative_tolerance),
      component_absolute_tolerances_(
          std::move(component_absolute_tolerances)) {
    if (!std::isfinite(relative_tolerance_) || relative_tolerance_ < 0.0) {
        throw ToleranceParameterError(
            std::nullopt,
            "continuous-state tolerances: relative tolerance must be finite "
            "and non-negative");
    }
    for (Eigen::Index index = 0; index < component_absolute_tolerances_.size(); ++index) {
        const double value = component_absolute_tolerances_[index];
        if (!std::isfinite(value) || value <= 0.0) {
            throw ToleranceParameterError(
                index, "continuous-state tolerances: absolute tolerance at entry " +
                           std::to_string(index) + " must be finite and positive");
        }
    }
}

}  // namespace orvd::integrators
