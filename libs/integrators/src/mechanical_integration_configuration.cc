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

void RequireValidNewtonCoordinates(int maximum_iterations,
                                   const CoordinateNewtonScales& translation,
                                   const CoordinateNewtonScales& angle,
                                   const CoordinateNewtonScales& quaternion) {
    using namespace newton_fields;
    if (maximum_iterations < 1)
        throw NewtonParameterError("", kMaximumIterations.name, " must be positive");
    const auto validate = [](const char* family, const CoordinateNewtonScales& scales) {
        for (const auto& [name, member] : kCoordinateScales) {
            const double value = scales.*member;
            if (!std::isfinite(value) || value <= 0)
                throw NewtonParameterError(family, name, " must be positive and finite");
        }
    };
    validate(kTranslation.name, translation);
    validate(kAngle.name, angle);
    validate(kQuaternion.name, quaternion);
}

}  // namespace orvd::integrators
