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
inline constexpr integrators::IntegrationParameterField kSeriesForceTolerance{
    "series_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::series_force_absolute_tolerance_newtons};
inline constexpr integrators::IntegrationParameterField kTyreLateralForceTolerance{
    "tyre_lateral_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::tyre_lateral_force_absolute_tolerance_newtons};
inline constexpr std::array kRequiredOdeTolerances{
    kRelativeTolerance, kPositionTolerance, kVelocityTolerance};
inline constexpr std::array kInternalOdeTolerances{kSeriesForceTolerance, kTyreLateralForceTolerance};

namespace newton_fields {
using integrators::IntegrationParameterField;
using integrators::newton_fields::kAccelerationReference;
using integrators::newton_fields::kAccelerationResidual;
using integrators::newton_fields::kCoordinateScales;
using integrators::newton_fields::kPositionCorrection;
using integrators::newton_fields::kVelocityCorrection;

inline constexpr IntegrationParameterField kMaximumIterations{
    integrators::newton_fields::kMaximumIterations.name, &NewmarkNewtonParameters::maximum_iterations};
inline constexpr IntegrationParameterField kTranslation{
    integrators::newton_fields::kTranslation.name, &NewmarkNewtonParameters::translation};
inline constexpr IntegrationParameterField kAngle{
    integrators::newton_fields::kAngle.name, &NewmarkNewtonParameters::angle};
inline constexpr IntegrationParameterField kQuaternion{
    integrators::newton_fields::kQuaternion.name, &NewmarkNewtonParameters::quaternion};
inline constexpr std::array kCoordinateFamilies{kTranslation, kAngle, kQuaternion};

inline constexpr IntegrationParameterField kSeriesForce{
    state_family_names::kSeriesForce, &NewmarkNewtonParameters::series_force};
inline constexpr IntegrationParameterField kTyreLateralForce{
    state_family_names::kTyreLateralForce, &NewmarkNewtonParameters::tyre_lateral_force};
inline constexpr std::array kInternalFamilies{kSeriesForce, kTyreLateralForce};
inline constexpr IntegrationParameterField kCorrection{"correction", &ForceNewtonScales::correction};
inline constexpr IntegrationParameterField kResidual{"residual", &ForceNewtonScales::residual};
inline constexpr IntegrationParameterField kReference{"reference", &ForceNewtonScales::reference};
inline constexpr std::array kForceScales{kCorrection, kResidual, kReference};
}  // namespace newton_fields

[[nodiscard]] std::string NewtonParameterPath(std::string_view family, std::string_view field);

}  // namespace orvd::configuration::internal
