#pragma once

#include "orvd/configuration/simulation_settings.h"

namespace orvd::testing {

inline constexpr configuration::SimulationSettings kSimulationSettingsExample{
    1'000'000'000,
    500'000,
    50'000'000,
    1,
    {configuration::OdeIntegrationParameters{configuration::OdeIntegrationMethod::kCvodeBdf2, 2e-6,
                                             3e-7, 4e-6, 0.2},
     1'000'000}};

}  // namespace orvd::testing
