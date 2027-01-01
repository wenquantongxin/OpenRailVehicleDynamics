#pragma once

#include <array>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Core>

namespace orvd::integrators {

/// Dimensional Newton scales, not local integration error tolerances.
/// Each coordinate family present in the model needs four positive finite scales.
struct CoordinateNewtonScales final {
    double position_correction{};
    double velocity_correction{};
    double acceleration_residual{};
    double acceleration_reference{};

    bool operator==(const CoordinateNewtonScales&) const = default;
};

struct NewmarkNewtonConfiguration final {
    int maximum_iterations{12};
    /// Free-body translation and prismatic joints: m, m/s, m/s², m/s².
    std::optional<CoordinateNewtonScales> translation;
    /// Revolute and Ball-RPY coordinates: rad, rad/s, rad/s², rad/s².
    std::optional<CoordinateNewtonScales> angle;
    /// Quaternion storage coordinates. All four scales are multiplied by each
    /// block's norm at the most recent successful initialization, including
    /// explicit synchronization. Synchronization recomputes that norm from the
    /// supplied state, so rounding may change the reference and expanded scales.
    /// The reference and scales are committed together only on success.
    std::optional<CoordinateNewtonScales> quaternion;
    /// Each vector has one positive finite scale per component of z, in that
    /// component's units. All three are empty when z is empty.
    Eigen::VectorXd internal_state_correction_scales;
    Eigen::VectorXd internal_state_residual_scales;
    Eigen::VectorXd internal_state_reference_scales;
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
}  // namespace newton_fields

// A declared Newton parameter, with its scale family when it belongs to one.
struct NewtonParameterError : std::invalid_argument {
    NewtonParameterError(std::string family, std::string field, std::string requirement);
    std::string family;
    std::string field;
};

void RequireValidNewtonIterationLimit(int maximum_iterations);

struct NewmarkConfiguration final {
    /// Positive finite nominal and maximum step size H, in seconds.
    /// Reaching the Newton iteration limit or a recoverable evaluation failure
    /// halves the attempted step. If the retry would fall below H/1024, the first
    /// recoverable failure of this step, if any, is rethrown. Two accepted
    /// substeps double the plan up to H. Synchronization restores H. A stop may
    /// limit the first try to less than H/1024.
    double nominal_step_size_seconds{};
    NewmarkNewtonConfiguration nonlinear_solver;
};

// Positive dimensional absolute scales for one successful initialization epoch.
// They remain fixed during nonlinear solves and ordinary advances. A successful
// explicit reinitialization may replace them together with the coordinate
// reference; a failed reinitialization replaces neither. These are not ODE
// local-error tolerances.
struct ExpandedNewmarkNewtonSettings final {
    int maximum_iterations{12};
    Eigen::VectorXd position_correction_scales;       // nq; units of q
    Eigen::VectorXd velocity_correction_scales;       // nq; units of qdot
    Eigen::VectorXd internal_state_correction_scales; // nz; units of z
    Eigen::VectorXd acceleration_residual_scales;     // nq; units of qddot
    Eigen::VectorXd internal_state_residual_scales;   // nz; units of z
    Eigen::VectorXd unknown_reference_scales;         // nq+nz; units of (b,z)
};

struct ZhaiConfiguration final {
    /// Positive finite equal-grid step size, in seconds.
    double step_size_seconds{};
};

}  // namespace orvd::integrators
