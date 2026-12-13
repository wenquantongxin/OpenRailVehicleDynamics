#include "orvd/integrators/mechanical_integration_configuration.h"

#include <utility>

namespace orvd::integrators {

NewtonParameterError::NewtonParameterError(std::string scale_family, std::string member,
                                           std::string requirement)
    : std::invalid_argument("Newmark configuration: nonlinear_solver." +
                            scale_family + (scale_family.empty() || member.empty() ? "" : ".") + member +
                            requirement),
      family(std::move(scale_family)),
      field(std::move(member)) {}

void RequireValidNewtonIterationLimit(int maximum_iterations) {
    if (maximum_iterations < 1)
        throw NewtonParameterError("", newton_fields::kMaximumIterations.name, " must be positive");
}

}  // namespace orvd::integrators
