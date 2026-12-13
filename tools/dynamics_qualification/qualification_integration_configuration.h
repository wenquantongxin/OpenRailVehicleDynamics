#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <variant>

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include "orvd/configuration/assembled_vehicle_system.h"
#include "orvd/configuration/simulation_settings.h"
#include "orvd/integrators/system_integration_configuration.h"

namespace orvd::dynamics_qualification {

struct ResolvedIntegrationConfiguration final {
    integrators::SystemIntegrationConfiguration configuration;
    nlohmann::json metadata;
};

[[nodiscard]] configuration::IntegrationParameters ReadIntegrationConfiguration(
    const std::filesystem::path& path);
[[nodiscard]] nlohmann::json RequestMetadata(const std::optional<configuration::IntegrationParameters>& request,
                                              const system_assembly::SystemInternalStateLayout& states);

// Resolves scenario defaults and physical tolerances into the public contract.
// The library binds Newton scale families to the model; the tool records only
// declared families and the independent output state layout.
[[nodiscard]] ResolvedIntegrationConfiguration ResolveIntegrationConfiguration(
    const std::optional<configuration::IntegrationParameters>& request,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_physical_state,
    const configuration::OdeIntegrationParameters& scenario_defaults);

}  // namespace orvd::dynamics_qualification
