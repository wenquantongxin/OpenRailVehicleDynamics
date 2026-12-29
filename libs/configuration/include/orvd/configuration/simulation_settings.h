#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "orvd/configuration/integration_state_families.h"
#include "orvd/integrators/system_integration_configuration.h"

namespace orvd::configuration {

enum class OdeIntegrationMethod { kCvodeBdf2, kCvodeBdf5, kRadau5 };

struct OdeIntegrationParameters {
    OdeIntegrationMethod method;
    double relative_tolerance;
    std::optional<double> generalized_position_absolute_tolerance{};
    std::optional<double> generalized_velocity_absolute_tolerance{};
    std::optional<double> series_force_absolute_tolerance_newtons{};
    std::optional<double> tyre_lateral_force_absolute_tolerance_newtons{};
    // C++ recipes default to CVODE's formula. BDF files must name the rule.
    integrators::BdfJacobianIncrementRule jacobian_increment_rule{
        integrators::BdfJacobianIncrementRule::kCvode};
    bool operator==(const OdeIntegrationParameters&) const = default;
};

struct CoordinateNewtonParameters {
    std::optional<double> position_correction{};
    std::optional<double> velocity_correction{};
    std::optional<double> acceleration_residual{};
    std::optional<double> acceleration_reference{};
    bool operator==(const CoordinateNewtonParameters&) const = default;
};

struct ForceNewtonParameters {
    std::optional<double> correction{};
    std::optional<double> residual{};
    std::optional<double> reference{};
    bool operator==(const ForceNewtonParameters&) const = default;
};

struct NewmarkNewtonParameters {
    int maximum_iterations{12};
    CoordinateNewtonParameters translation{};
    CoordinateNewtonParameters angle{};
    CoordinateNewtonParameters quaternion{};
    ForceNewtonParameters series_force{};
    ForceNewtonParameters tyre_lateral_force{};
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
                                 std::int64_t frame_period, std::uint64_t cores,
                                 IntegrationParameters parameters)
        : duration_nanoseconds(duration),
          sample_period_nanoseconds(sample_period),
          frame_period_nanoseconds(frame_period),
          core_count(cores),
          integration(std::move(parameters)) {}

    std::int64_t duration_nanoseconds;
    std::int64_t sample_period_nanoseconds;
    std::int64_t frame_period_nanoseconds;
    std::uint64_t core_count;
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

// Standalone requests can be checked before the model is known.
void RequireValidIntegrationParameters(const IntegrationParameters& parameters);
void RequireValidIntegrationForStates(const IntegrationParameters& parameters,
                                      const IntegrationStateFamilies& states);
// One uninterrupted advance covers the entire run, including any shorter final step.
void RequireValidSimulationSettings(const SimulationSettings& settings,
                                    const IntegrationStateFamilies& states);

[[nodiscard]] SimulationSettings ReadSimulationSettings(const std::filesystem::path& path);

// A standalone file contains the same integration object as the simulation settings.
[[nodiscard]] IntegrationParameters ReadIntegrationConfiguration(const std::filesystem::path& path);
void WriteIntegrationConfiguration(const std::filesystem::path& path,
                                   const IntegrationParameters& parameters);

}  // namespace orvd::configuration
