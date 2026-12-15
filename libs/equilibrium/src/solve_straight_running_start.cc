#include "orvd/equilibrium/solve_straight_running_start.h"

#include <stdexcept>
#include <utility>

#include "steady_state.h"
#include "wheels.h"

namespace orvd::equilibrium {

configuration::MechanicalAssemblyInput SolveStraightRunningStart(
    const configuration::MechanicalAssemblyInput& input, double speed_meters_per_second) {
    if (!(speed_meters_per_second > 0.0))
        throw std::invalid_argument("a vehicle starts to run at a positive speed");
    internal::RequireNoTyres(input);
    internal::VehicleAtRest vehicle(input);
    const auto motion = internal::CalcRollingMotion(vehicle, speed_meters_per_second);
    return internal::SolveSteadyState(std::move(vehicle), motion);
}

}  // namespace orvd::equilibrium
