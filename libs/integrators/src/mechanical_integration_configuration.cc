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

void RequireValidNewtonParameters(const NewmarkNewtonConfiguration& solver) {
    if (solver.maximum_iterations < 1)
        throw NewtonParameterError("", "maximum_iterations", " must be positive");
    const auto positive = [](double value, const char* family, const char* field) {
        if (!std::isfinite(value) || value <= 0)
            throw NewtonParameterError(family, field, " must be positive and finite");
    };
    const auto validate_family = [&](const CoordinateNewtonScales& scales, const char* family) {
        positive(scales.position_correction, family, "position_correction");
        positive(scales.velocity_correction, family, "velocity_correction");
        positive(scales.acceleration_residual, family, "acceleration_residual");
        positive(scales.acceleration_reference, family, "acceleration_reference");
    };
    validate_family(solver.translation, "translation");
    validate_family(solver.angle, "angle");
    validate_family(solver.quaternion, "quaternion");
    positive(solver.force.correction, "force", "correction");
    positive(solver.force.residual, "force", "residual");
    positive(solver.force.reference, "force", "reference");
}

}  // namespace orvd::integrators
