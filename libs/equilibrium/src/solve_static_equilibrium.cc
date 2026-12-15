#include "orvd/equilibrium/solve_static_equilibrium.h"

#include "steady_state.h"
#include "wheels.h"

namespace orvd::equilibrium {

configuration::MechanicalAssemblyInput SolveStaticEquilibrium(
    const configuration::MechanicalAssemblyInput& input) {
    internal::RequireNoTyres(input);
    return internal::SolveSteadyState(internal::VehicleAtRest(input), {});
}

}  // namespace orvd::equilibrium
