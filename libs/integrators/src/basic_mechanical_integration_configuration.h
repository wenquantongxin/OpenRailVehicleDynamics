#pragma once

#include "orvd/integrators/mechanical_integration_configuration.h"

namespace orvd::integrators::internal {

struct NewmarkCoreConfiguration final {
    double step_size_seconds{};
    ExpandedNewmarkNewtonSettings nonlinear_solver;
};

}  // namespace orvd::integrators::internal
