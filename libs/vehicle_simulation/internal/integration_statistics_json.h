#pragma once

#include <nlohmann/json_fwd.hpp>

#include "orvd/vehicle_simulation/vehicle_integration.h"

namespace orvd::vehicle_simulation {

[[nodiscard]] nlohmann::json IntegrationStatisticsToJson(
    const integrators::ContinuousStateIntegrationStatistics& statistics);

[[nodiscard]] nlohmann::json EffectiveSettingsToJson(const integrators::EffectiveIntegrationSettings& settings);
[[nodiscard]] nlohmann::json IntegrationPerformanceToJson(const VehicleIntegration& integration);
[[nodiscard]] nlohmann::json IntegrationWorkToJson(const IntegrationWorkLedger& work);
[[nodiscard]] nlohmann::json IntegrationTimingsToJson(const IntegrationTimings& timings);

}  // namespace orvd::vehicle_simulation
