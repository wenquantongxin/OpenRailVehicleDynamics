#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/integrators/system_integration_configuration.h"

namespace orvd::configuration {

enum class OdeIntegrationMethod { kCvodeBdf2, kCvodeBdf5, kRadau5 };

struct OdeIntegrationParameters {
    OdeIntegrationMethod method;
    double relative_tolerance;
    double generalized_position_absolute_tolerance;
    double generalized_velocity_absolute_tolerance;
    double series_force_absolute_tolerance_newtons;
    // Required by the tyre lateral force state family. Zero denotes an unspecified tolerance.
    double tyre_lateral_force_absolute_tolerance_newtons{};
    bool operator==(const OdeIntegrationParameters&) const = default;
};

struct ForceNewtonScales {
    double correction{};
    double residual{};
    double reference{};
    bool operator==(const ForceNewtonScales&) const = default;
};

struct NewmarkNewtonParameters {
    int maximum_iterations{12};
    integrators::CoordinateNewtonScales translation;
    integrators::CoordinateNewtonScales angle;
    integrators::CoordinateNewtonScales quaternion;
    ForceNewtonScales force;  // Series element internal forces, in N.
    ForceNewtonScales tyre{};  // Tyre lateral forces, in N. All zeros denote unspecified scales.
    bool operator==(const NewmarkNewtonParameters&) const = default;
};

struct NewmarkIntegrationParameters {
    std::uint64_t step_size_nanoseconds{};
    NewmarkNewtonParameters newton;
    bool operator==(const NewmarkIntegrationParameters&) const = default;
};

struct ZhaiIntegrationParameters {
    std::uint64_t step_size_nanoseconds{};
    bool operator==(const ZhaiIntegrationParameters&) const = default;
};

using IntegrationMethod =
    std::variant<OdeIntegrationParameters, NewmarkIntegrationParameters, ZhaiIntegrationParameters>;

struct IntegrationParameters {
    IntegrationMethod method;
    std::size_t maximum_internal_steps_per_advance;
    bool operator==(const IntegrationParameters&) const = default;
};

// Fixed and nominal method steps are recorded as integer nanoseconds.
[[nodiscard]] constexpr double IntegrationStepSeconds(std::uint64_t nanoseconds) {
    return static_cast<double>(nanoseconds) * 1e-9;
}

struct SimulationSettings {
    constexpr SimulationSettings(std::int64_t duration, std::int64_t sample_period,
                                 std::int64_t frame_period, IntegrationParameters parameters)
        : duration_nanoseconds(duration),
          sample_period_nanoseconds(sample_period),
          frame_period_nanoseconds(frame_period),
          integration(std::move(parameters)) {}

    std::int64_t duration_nanoseconds;
    std::int64_t sample_period_nanoseconds;
    std::int64_t frame_period_nanoseconds;
    IntegrationParameters integration;
    bool operator==(const SimulationSettings&) const = default;
};

class SimulationSettingsError : public std::invalid_argument {
  public:
    SimulationSettingsError(std::string field, std::string reason);
    std::string field;
};

[[nodiscard]] std::string_view IntegrationMethodWord(const IntegrationMethod& method);
[[nodiscard]] OdeIntegrationMethod OdeMethodFromWord(std::string_view word);
void RequireValidIntegrationParameters(const IntegrationParameters& parameters,
                                       bool has_series_force_states, bool has_tyre_states = false);
// One uninterrupted advance covers the entire run, including any shorter final step.
void RequireValidSimulationSettings(const SimulationSettings& settings,
                                    bool has_series_force_states, bool has_tyre_states = false);

[[nodiscard]] SimulationSettings ReadSimulationSettings(const std::filesystem::path& path);

// A standalone file contains the same integration object as the simulation settings.
[[nodiscard]] IntegrationParameters ReadIntegrationConfiguration(const std::filesystem::path& path);
void WriteIntegrationConfiguration(const std::filesystem::path& path,
                                   const IntegrationParameters& parameters);

}  // namespace orvd::configuration
