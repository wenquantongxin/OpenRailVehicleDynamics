#pragma once

#include <stdexcept>

namespace orvd::multibody_constraints {

// The constraints cannot be upheld at a position: it does not close, or equations that are
// independent elsewhere are not there. An integrator that meets this on a trial step may go on with
// a shorter one.
class ConstraintFailure final : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

// A stated start is off the constraints by more than rounding: its positions leave them open, or
// its velocities contradict them, and nothing that was asked to follow makes up for it.
class StartOffConstraints final : public std::invalid_argument {
  public:
    using std::invalid_argument::invalid_argument;
};

}  // namespace orvd::multibody_constraints
