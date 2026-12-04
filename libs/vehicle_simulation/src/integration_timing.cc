#include "integration_timing.h"

#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace orvd::vehicle_simulation {

double IntegrationTimings::total_wall_seconds() const noexcept {
    return backend_construction_wall_seconds + advance_wall_seconds + synchronization_wall_seconds;
}

ScopedIntegrationTimer::ScopedIntegrationTimer(double& accumulated_seconds)
    : accumulated_seconds_(accumulated_seconds), begin_(std::chrono::steady_clock::now()) {}

ScopedIntegrationTimer::~ScopedIntegrationTimer() noexcept {
    accumulated_seconds_ += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - begin_).count();
}

}  // namespace orvd::vehicle_simulation
