#pragma once

#include "orvd/configuration/simulation_settings.h"
#include "strict_json.h"

namespace orvd::configuration::internal {

[[nodiscard]] IntegrationParameters DecodeIntegrationParameters(const strict_json::Json& object,
                                                                const std::string& path);
[[nodiscard]] strict_json::Json EncodeIntegrationParameters(
    const IntegrationParameters& parameters);
[[nodiscard]] strict_json::Json EncodeSimulationSettings(const SimulationSettings& settings,
                                                         const std::string& path);
[[nodiscard]] SimulationSettings DecodeSimulationSettings(const strict_json::Json& document,
                                                          const std::string& path);

}  // namespace orvd::configuration::internal
