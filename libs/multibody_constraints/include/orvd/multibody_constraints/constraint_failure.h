#pragma once

#include <stdexcept>

namespace orvd::multibody_constraints {

// Constraint evaluation, closure or the check along a step failed.
// An integrator may retry a trial step with a shorter one.
class ConstraintFailure final : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

// The stated start cannot be fitted to the constraints by the changes allowed. This includes
// an undefined distance direction and fitted velocities that admit no compatible acceleration.
class StartOffConstraints final : public std::invalid_argument {
  public:
    using std::invalid_argument::invalid_argument;
};

}  // namespace orvd::multibody_constraints
