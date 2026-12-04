#pragma once

#include <array>
#include <stdexcept>
#include <string>

namespace orvd::integrators {

/// Dimensional Newton scales, not local integration error tolerances.
/// Every field must be positive and finite, including unused coordinate families.
struct CoordinateNewtonScales final {
    double position_correction{};
    double velocity_correction{};
    double acceleration_residual{};
    double acceleration_reference{};

    bool operator==(const CoordinateNewtonScales&) const = default;
};

/// Scales for series spring-damper force states, all in N.
struct SeriesForceNewtonScales final {
    double correction{};
    double residual{};
    double reference{};

    bool operator==(const SeriesForceNewtonScales&) const = default;
};

struct NewmarkNewtonConfiguration final {
    int maximum_iterations{12};
    /// Free-body translation and prismatic joints: m, m/s, m/s², m/s².
    CoordinateNewtonScales translation;
    /// Revolute and Ball-RPY coordinates: rad, rad/s, rad/s², rad/s².
    CoordinateNewtonScales angle;
    /// Quaternion storage coordinates. All four scales are multiplied by each
    /// block's norm at the most recent successful initialization, including
    /// explicit synchronization. Synchronization recomputes that norm from the
    /// supplied state, so rounding may change the reference and expanded scales.
    /// The reference and scales are committed together only on success.
    CoordinateNewtonScales quaternion;
    /// Series spring-damper internal forces. Unused when there are no force states.
    SeriesForceNewtonScales force;
    bool operator==(const NewmarkNewtonConfiguration&) const = default;
};

// A parameter's name follows its member through validation, file I/O and editing.
template <class Record, class Value>
struct IntegrationParameterField {
    const char* name;
    Value Record::* member;
};

namespace newton_fields {
inline constexpr IntegrationParameterField kMaximumIterations{
    "maximum_iterations", &NewmarkNewtonConfiguration::maximum_iterations};
inline constexpr IntegrationParameterField kTranslation{
    "translation", &NewmarkNewtonConfiguration::translation};
inline constexpr IntegrationParameterField kAngle{"angle", &NewmarkNewtonConfiguration::angle};
inline constexpr IntegrationParameterField kQuaternion{
    "quaternion", &NewmarkNewtonConfiguration::quaternion};
inline constexpr IntegrationParameterField kForce{"force", &NewmarkNewtonConfiguration::force};
inline constexpr std::array kCoordinateFamilies{kTranslation, kAngle, kQuaternion};

inline constexpr IntegrationParameterField kPositionCorrection{
    "position_correction", &CoordinateNewtonScales::position_correction};
inline constexpr IntegrationParameterField kVelocityCorrection{
    "velocity_correction", &CoordinateNewtonScales::velocity_correction};
inline constexpr IntegrationParameterField kAccelerationResidual{
    "acceleration_residual", &CoordinateNewtonScales::acceleration_residual};
inline constexpr IntegrationParameterField kAccelerationReference{
    "acceleration_reference", &CoordinateNewtonScales::acceleration_reference};
inline constexpr std::array kCoordinateScales{
    kPositionCorrection, kVelocityCorrection, kAccelerationResidual, kAccelerationReference};

inline constexpr IntegrationParameterField kCorrection{
    "correction", &SeriesForceNewtonScales::correction};
inline constexpr IntegrationParameterField kResidual{
    "residual", &SeriesForceNewtonScales::residual};
inline constexpr IntegrationParameterField kReference{
    "reference", &SeriesForceNewtonScales::reference};
inline constexpr std::array kForceScales{kCorrection, kResidual, kReference};
}  // namespace newton_fields

// A declared Newton parameter, with its scale family when it belongs to one.
struct NewtonParameterError : std::invalid_argument {
    NewtonParameterError(std::string family, std::string field, std::string requirement);
    std::string family;
    std::string field;
};

void RequireValidNewtonParameters(const NewmarkNewtonConfiguration& solver,
                                  bool include_series_force_parameters);

struct NewmarkConfiguration final {
    /// Positive finite nominal and maximum step size, in seconds.
    /// Newton iteration exhaustion halves the attempted step, with retry floor
    /// H/1024. Two successfully published substeps double the plan up to H;
    /// successful synchronization restores H. This is nonlinear failure
    /// recovery, not local truncation-error control. Stop-limited first attempts
    /// may be shorter than the retry floor.
    double nominal_step_size_seconds{};
    NewmarkNewtonConfiguration nonlinear_solver;
};

struct ZhaiConfiguration final {
    /// Positive finite equal-grid step size, in seconds.
    double step_size_seconds{};
};

}  // namespace orvd::integrators
