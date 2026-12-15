#include "orvd/equilibrium/solve_static_equilibrium.h"

#include <utility>

#include "steady_state.h"

namespace orvd::equilibrium {

configuration::MechanicalAssemblyInput SolveStaticEquilibrium(
    const configuration::MechanicalAssemblyInput& input) {
    const internal::RollingMotion none;
    internal::VehicleOnTrack vehicle(input);
    internal::Adopt(internal::Settle(vehicle, none), none, vehicle);
    return std::move(vehicle.input);
}

}  // namespace orvd::equilibrium
