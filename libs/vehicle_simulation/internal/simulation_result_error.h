#pragma once

#include <stdexcept>
#include <string>

namespace orvd::vehicle_simulation {

[[noreturn]] inline void RejectSimulationResult(std::string detail) {
    throw std::runtime_error("vehicle simulation: " + detail);
}

}  // namespace orvd::vehicle_simulation
