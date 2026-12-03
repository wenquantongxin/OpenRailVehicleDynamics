#pragma once

#include <array>
#include <string_view>

#include "orvd/configuration/simulation_settings.h"

namespace orvd::configuration::internal {

template <class Record>
struct IntegrationNumber {
    std::string_view name;
    double Record::* member;
};

using CoordinateScales = integrators::CoordinateNewtonScales;
using ForceScales = integrators::SeriesForceNewtonScales;

inline constexpr auto kOdeTolerances = std::to_array<IntegrationNumber<OdeIntegrationParameters>>({
    {"relative_tolerance", &OdeIntegrationParameters::relative_tolerance},
    {"generalized_position_absolute_tolerance",
     &OdeIntegrationParameters::generalized_position_absolute_tolerance},
    {"generalized_velocity_absolute_tolerance",
     &OdeIntegrationParameters::generalized_velocity_absolute_tolerance},
    {"series_force_absolute_tolerance_newtons",
     &OdeIntegrationParameters::series_force_absolute_tolerance_newtons},
});
inline constexpr auto kCoordinateScales = std::to_array<IntegrationNumber<CoordinateScales>>({
    {"position_correction", &CoordinateScales::position_correction},
    {"velocity_correction", &CoordinateScales::velocity_correction},
    {"acceleration_residual", &CoordinateScales::acceleration_residual},
    {"acceleration_reference", &CoordinateScales::acceleration_reference},
});
inline constexpr auto kForceScales = std::to_array<IntegrationNumber<ForceScales>>({
    {"correction", &ForceScales::correction},
    {"residual", &ForceScales::residual},
    {"reference", &ForceScales::reference},
});
using Newton = integrators::NewmarkNewtonConfiguration;
struct CoordinateFamily {
    std::string_view name;
    CoordinateScales Newton::* member;
};
inline constexpr auto kCoordinateFamilies = std::to_array<CoordinateFamily>({
    {"translation", &Newton::translation},
    {"angle", &Newton::angle},
    {"quaternion", &Newton::quaternion},
});

}  // namespace orvd::configuration::internal
