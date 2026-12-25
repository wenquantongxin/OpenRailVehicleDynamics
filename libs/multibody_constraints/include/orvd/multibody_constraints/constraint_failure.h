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

}  // namespace orvd::multibody_constraints
