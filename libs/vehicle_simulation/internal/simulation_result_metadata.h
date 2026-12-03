#pragma once

#include <chrono>
#include <filesystem>
#include <optional>

#include <nlohmann/json.hpp>

#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace orvd::vehicle_simulation {

// A single startup snapshot of requested execution resources. It neither
// starts an OpenMP team nor changes thread placement or numerical behavior.
[[nodiscard]] nlohmann::json CaptureExecutionConditions(
    const forces::WheelRailContactForcePlan& contact_plan);

[[nodiscard]] nlohmann::json IntegrationStatisticsToJson(
    const integrators::ContinuousStateIntegrationStatistics& statistics);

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

// Records public numerical classifications and original non-numerical
// exception categories. Private core failures are translated by the library.
[[nodiscard]] nlohmann::json IntegrationFailureToJson(std::exception_ptr failure);

[[nodiscard]] std::filesystem::path FailureResultPath(
    const std::filesystem::path& output_directory);

// The success directory and failure result must be absent. The success
// directory's sibling .partial may remain alive while a failure is recorded.
void RequireFailureResultDestinationAvailable(
    const std::filesystem::path& output_directory);

// Publish an object with status FAILED, through an exclusively owned temporary
// directory and an atomic no-replace hard link. Existing paths are never
// overwritten. Filesystems without hard-link support report an I/O failure.
void PublishFailureResult(const std::filesystem::path& output_directory,
                          const nlohmann::json& payload);

// Intended for a runner's catch block: nullopt means published; a populated
// string describes the secondary write failure (possibly empty under memory
// pressure). The caller retains and rethrows its original exception.
[[nodiscard]] std::optional<std::string> TryPublishFailureResult(
    const std::filesystem::path& output_directory,
    const nlohmann::json& payload) noexcept;

// Method-independent physical [q; v; z] ownership. Every range comes from the
// assembled model and binding, not a vehicle-specific positional convention.
// Geometry tags describe stored coordinates; scale_multiplier records only
// quaternion storage norm and is not a trajectory-comparison error budget.
[[nodiscard]] nlohmann::json DescribeContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state);

[[nodiscard]] nlohmann::json ContinuousStateObservationContract(
    const configuration::SimulationSampleClock& clock);
[[nodiscard]] nlohmann::json IntegrationWorkToJson(const IntegrationWorkLedger& work);
[[nodiscard]] nlohmann::json IntegrationTimingsToJson(const IntegrationTimings& timings);

// Attaches the caller's input provenance to the numerical failure from this attempt.
struct SimulationFailureArchive {
    std::filesystem::path output_directory;
    nlohmann::json configuration_metadata;
    void operator()(const IntegrationFailure& failure) const;
};

}  // namespace orvd::vehicle_simulation
