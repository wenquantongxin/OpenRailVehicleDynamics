#pragma once

#include <chrono>

namespace orvd::vehicle_simulation {

// The referenced accumulator must outlive the scope. This timer also closes
// during exception unwinding; it never queries or changes an integrator.
class ScopedIntegrationTimer final {
   public:
    explicit ScopedIntegrationTimer(double& accumulated_seconds);
    ~ScopedIntegrationTimer() noexcept;
    ScopedIntegrationTimer(const ScopedIntegrationTimer&) = delete;
    ScopedIntegrationTimer& operator=(const ScopedIntegrationTimer&) = delete;
    ScopedIntegrationTimer(ScopedIntegrationTimer&&) = delete;
    ScopedIntegrationTimer& operator=(ScopedIntegrationTimer&&) = delete;

   private:
    double& accumulated_seconds_;
    std::chrono::steady_clock::time_point begin_;
};

}  // namespace orvd::vehicle_simulation
