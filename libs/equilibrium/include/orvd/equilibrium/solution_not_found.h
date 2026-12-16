#pragma once

#include <stdexcept>

namespace orvd::equilibrium {

// A solver found nothing that meets its conditions. That does not say that there is
// nothing.
class SolutionNotFound : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};

}  // namespace orvd::equilibrium
