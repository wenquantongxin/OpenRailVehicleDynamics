#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>
#include <iosfwd>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>

#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/configuration/simulation_settings.h"

namespace orvd::configuration {
class AssembledVehicleSystem;
class SimulationSampleClock;
}  // namespace orvd::configuration

namespace orvd::forces {
class WheelRailContactForcePlan;
}

namespace orvd::vehicle_simulation {

struct IntegrationFailure;
class PassiveContactSamples;
class SimulationResultDirectory;
class VehicleIntegration;

struct ProjectSpectrumLocation {
    std::string property;
};

struct PassiveTrackInputs {
    double layout_station_meters;
    std::map<std::string, double> longitudinal_velocities_meters_per_second;
    // Smooth track, library identifier, resolved manifest path, or a spectrum in the project.
    std::variant<std::monostate, std::string, std::filesystem::path, ProjectSpectrumLocation>
        irregularity;
};

struct PassiveSimulationInputs {
    std::filesystem::path project_file, data_root;
    std::string vehicle_name, mechanical_definition_identifier, load_condition_identifier;
    double gravitational_acceleration_meters_per_second_squared;
    configuration::SimulationSettings settings;
    std::optional<PassiveTrackInputs> track;
    std::optional<configuration::StartupWheelRailBinding> wheel_rail;
};

// The identifiers and frames used in the contact observation tables.
void WriteContactObservationColumns(std::ostream& output,
                                    const forces::WheelRailContactForcePlan& contact,
                                    std::optional<std::string_view> schema_identifier);

struct ContactPatchConvention {
    std::string_view interface_totals_frame, contact_point_origin;
    std::string_view local_tangential_forces, primary_patch_rule;
    std::size_t maximum_returned_patch_count;
};
[[nodiscard]] ContactPatchConvention DescribeContactPatchConvention();

// Writes the trajectory, observations and numerical accounts, then publishes the complete
// directory. With no contact samples, observes every body in world coordinates.
void PublishPassiveSimulationResult(
    SimulationResultDirectory& directory, const configuration::AssembledVehicleSystem& assembled,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& sampled_states, const VehicleIntegration& integration,
    const PassiveContactSamples* contact_samples, const PassiveSimulationInputs& inputs);

// The path is present only if this call published the failure archive.
[[nodiscard]] std::optional<std::filesystem::path> RecordPassiveSimulationFailure(
    const std::filesystem::path& output_directory, const PassiveSimulationInputs& inputs,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state, const IntegrationFailure& failure);

}  // namespace orvd::vehicle_simulation
