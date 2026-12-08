#pragma once

#include <array>
#include <string>
#include <string_view>

#include "orvd/configuration/simulation_settings.h"

namespace orvd::configuration::internal {

inline constexpr integrators::IntegrationParameterField kRelativeTolerance{
    "relative_tolerance", &OdeIntegrationParameters::relative_tolerance};
inline constexpr integrators::IntegrationParameterField kPositionTolerance{
    "generalized_position_absolute_tolerance",
    &OdeIntegrationParameters::generalized_position_absolute_tolerance};
inline constexpr integrators::IntegrationParameterField kVelocityTolerance{
    "generalized_velocity_absolute_tolerance",
    &OdeIntegrationParameters::generalized_velocity_absolute_tolerance};
inline constexpr integrators::IntegrationParameterField kForceTolerance{
    "series_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::series_force_absolute_tolerance_newtons};
inline constexpr integrators::IntegrationParameterField kTyreTolerance{
    "tyre_lateral_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::tyre_lateral_force_absolute_tolerance_newtons};
inline constexpr std::array kRequiredOdeTolerances{
    kRelativeTolerance, kPositionTolerance, kVelocityTolerance, kForceTolerance};

[[nodiscard]] std::string NewtonParameterPath(std::string_view family, std::string_view field);

}  // namespace orvd::configuration::internal
