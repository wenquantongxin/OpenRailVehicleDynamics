#include "orvd/integrators/mechanical_integration_configuration.h"

#include <cmath>
#include <utility>

namespace orvd::integrators {

NewtonParameterError::NewtonParameterError(std::string scale_family, std::string member,
                                           std::string requirement)
    : std::invalid_argument("Newmark configuration: nonlinear_solver." +
                            (scale_family.empty() ? "" : scale_family + ".") + member +
                            requirement),
      family(std::move(scale_family)),
      field(std::move(member)) {}

void RequireValidNewtonParameters(const NewmarkNewtonConfiguration& solver,
                                  bool include_series_force_parameters) {
    using namespace newton_fields;
    if (solver.maximum_iterations < 1)
        throw NewtonParameterError("", kMaximumIterations.name, " must be positive");
    const auto validate_scales = [&](const auto& family, const auto& fields) {
        const auto& scales = solver.*family.member;
        for (const auto& [name, member] : fields) {
            const double value = scales.*member;
            if (!std::isfinite(value) || value <= 0)
                throw NewtonParameterError(family.name, name, " must be positive and finite");
        }
    };
    for (const auto& family : kCoordinateFamilies)
        validate_scales(family, kCoordinateScales);
    if (include_series_force_parameters)
        validate_scales(kForce, kForceScales);
}

}  // namespace orvd::integrators
