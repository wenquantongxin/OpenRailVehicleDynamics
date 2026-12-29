#pragma once

#include <array>
#include <string>
#include <string_view>

#include "orvd/configuration/simulation_settings.h"

namespace orvd::configuration::internal {

template <class Record, class Value>
struct StateParameterField {
    const char* name;
    Value Record::* member;
    bool (*applies)(const IntegrationStateFamilies&);
};

inline constexpr auto kHasCoordinates = [](const IntegrationStateFamilies& s) { return s.HasMechanicalCoordinates(); };
inline constexpr auto kHasSeriesForce = [](const IntegrationStateFamilies& s) { return s.series_force != 0; };
inline constexpr auto kHasTyreLateralForce = [](const IntegrationStateFamilies& s) { return s.tyre_lateral_force != 0; };

inline constexpr integrators::IntegrationParameterField kJacobianIncrementRule{
    "jacobian_increment_rule", &OdeIntegrationParameters::jacobian_increment_rule};
[[nodiscard]] constexpr bool IsBdf(OdeIntegrationMethod method) {
    return method == OdeIntegrationMethod::kCvodeBdf2 || method == OdeIntegrationMethod::kCvodeBdf5;
}
[[nodiscard]] std::string_view JacobianIncrementRuleWord(
    integrators::BdfJacobianIncrementRule rule);
[[nodiscard]] integrators::BdfJacobianIncrementRule JacobianIncrementRuleFromWord(
    std::string_view word, std::string_view field = kJacobianIncrementRule.name);

inline constexpr integrators::IntegrationParameterField kRelativeTolerance{
    "relative_tolerance", &OdeIntegrationParameters::relative_tolerance};
inline constexpr StateParameterField kPositionTolerance{
    "generalized_position_absolute_tolerance",
    &OdeIntegrationParameters::generalized_position_absolute_tolerance, kHasCoordinates};
inline constexpr StateParameterField kVelocityTolerance{
    "generalized_velocity_absolute_tolerance",
    &OdeIntegrationParameters::generalized_velocity_absolute_tolerance, kHasCoordinates};
inline constexpr StateParameterField kSeriesForceTolerance{
    "series_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::series_force_absolute_tolerance_newtons, kHasSeriesForce};
inline constexpr StateParameterField kTyreLateralForceTolerance{
    "tyre_lateral_force_absolute_tolerance_newtons",
    &OdeIntegrationParameters::tyre_lateral_force_absolute_tolerance_newtons, kHasTyreLateralForce};
inline constexpr std::array kAbsoluteTolerances{
    kPositionTolerance, kVelocityTolerance, kSeriesForceTolerance, kTyreLateralForceTolerance};

namespace newton_fields {
using integrators::IntegrationParameterField;
namespace numeric = integrators::newton_fields;

inline constexpr IntegrationParameterField kMaximumIterations{
    numeric::kMaximumIterations.name, &NewmarkNewtonParameters::maximum_iterations};
inline constexpr StateParameterField kTranslation{
    numeric::kTranslation.name, &NewmarkNewtonParameters::translation,
    [](const IntegrationStateFamilies& s) { return s.translation != 0; }};
inline constexpr StateParameterField kAngle{
    numeric::kAngle.name, &NewmarkNewtonParameters::angle,
    [](const IntegrationStateFamilies& s) { return s.angle != 0; }};
inline constexpr StateParameterField kQuaternion{
    numeric::kQuaternion.name, &NewmarkNewtonParameters::quaternion,
    [](const IntegrationStateFamilies& s) { return s.quaternion != 0; }};
inline constexpr std::array kCoordinateFamilies{kTranslation, kAngle, kQuaternion};
inline constexpr IntegrationParameterField kPositionCorrection{
    numeric::kPositionCorrection.name, &CoordinateNewtonParameters::position_correction};
inline constexpr IntegrationParameterField kVelocityCorrection{
    numeric::kVelocityCorrection.name, &CoordinateNewtonParameters::velocity_correction};
inline constexpr IntegrationParameterField kAccelerationResidual{
    numeric::kAccelerationResidual.name, &CoordinateNewtonParameters::acceleration_residual};
inline constexpr IntegrationParameterField kAccelerationReference{
    numeric::kAccelerationReference.name, &CoordinateNewtonParameters::acceleration_reference};
inline constexpr std::array kCoordinateScales{
    kPositionCorrection, kVelocityCorrection, kAccelerationResidual, kAccelerationReference};

inline constexpr StateParameterField kSeriesForce{
    state_family_names::kSeriesForce, &NewmarkNewtonParameters::series_force, kHasSeriesForce};
inline constexpr StateParameterField kTyreLateralForce{
    state_family_names::kTyreLateralForce, &NewmarkNewtonParameters::tyre_lateral_force, kHasTyreLateralForce};
inline constexpr std::array kInternalFamilies{kSeriesForce, kTyreLateralForce};
inline constexpr IntegrationParameterField kCorrection{"correction", &ForceNewtonParameters::correction};
inline constexpr IntegrationParameterField kResidual{"residual", &ForceNewtonParameters::residual};
inline constexpr IntegrationParameterField kReference{"reference", &ForceNewtonParameters::reference};
inline constexpr std::array kForceScales{kCorrection, kResidual, kReference};

template <class Visitor>
void VisitFamilies(Visitor visit) {
    for (const auto& family : kCoordinateFamilies)
        visit(family, kCoordinateScales);
    for (const auto& family : kInternalFamilies)
        visit(family, kForceScales);
}
}  // namespace newton_fields

[[nodiscard]] std::string NewtonParameterPath(std::string_view family, std::string_view field);

}  // namespace orvd::configuration::internal
