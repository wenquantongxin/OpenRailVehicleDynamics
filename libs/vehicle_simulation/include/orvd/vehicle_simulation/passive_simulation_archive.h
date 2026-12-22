#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <filesystem>
#include <functional>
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

namespace orvd::system_assembly {
struct HeldInputs;
class SystemRuntimeContext;
}

namespace orvd::vehicle_simulation {

// Inputs in effect when each output state was sampled, including at input events.
using SampleHeldInputs = std::function<const system_assembly::HeldInputs&(std::size_t)>;

struct ContactDetailRequest;
struct IntegrationFailure;
class PassiveContactObservationPlan;
class SimulationResultDirectory;
class VehicleIntegration;

struct ContactPatchConvention {
    std::string_view interface_totals_frame, contact_point_origin;
    std::string_view local_tangential_forces, primary_patch_rule;
    std::size_t maximum_returned_patch_count;
};
// How the contact tables read with the default contact solver.
[[nodiscard]] ContactPatchConvention DescribeContactPatchConvention();

struct PassiveTrackInputs {
    std::map<std::string, double> longitudinal_velocities_meters_per_second;
    // An external dataset is identified by a library name or a resolved manifest path.
    std::variant<std::monostate, std::string, std::filesystem::path> external_irregularity;
};

struct PassiveSimulationInputs {
    std::filesystem::path project_file, data_root;
    std::string vehicle_name, mechanical_definition_identifier, load_condition_identifier;
    double gravitational_acceleration_meters_per_second_squared;
    configuration::SimulationSettings settings;
    std::optional<PassiveTrackInputs> track;
    std::optional<configuration::StartupWheelRailBinding> wheel_rail;
    // Where the run placed the rail of each wheel-rail interface, by its name.
    std::map<std::string, double> nominal_rail_offsets_meters{};
    // Where a contact point is measured from and which point of a patch it is.
    // Another contact solver has another point.
    std::string contact_point_origin{DescribeContactPatchConvention().contact_point_origin};
};

// The nominal rail offset of every wheel-rail interface, along +z_T, by the interface's name,
// as `context` holds it; empty without wheel-rail contact.
[[nodiscard]] std::map<std::string, double> NominalRailOffsetsByInterface(
    const configuration::AssembledVehicleSystem& assembled,
    const system_assembly::SystemRuntimeContext& context);

// The identifiers and frames used in the contact observation tables.
void WriteContactObservationColumns(std::ostream& output,
                                    const forces::WheelRailContactForcePlan& contact,
                                    std::optional<std::string_view> schema_identifier);

// Writes the trajectory, observations and numerical accounts, then publishes the complete
// directory. Observations use the accepted context's load and damping parameters.
// Supply the input history when held inputs changed at events during the run. A contact
// detail request is served while the contact tables are gathered, before the directory
// is published: what its consumer writes into the working directory goes with the rest.
void PublishPassiveSimulationResult(
    SimulationResultDirectory& directory, const configuration::AssembledVehicleSystem& assembled,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& sampled_states, const VehicleIntegration& integration,
    const system_assembly::SystemRuntimeContext& accepted, const PassiveContactObservationPlan* contact,
    const PassiveSimulationInputs& inputs, const SampleHeldInputs& held_inputs_at_sample = {},
    const ContactDetailRequest* contact_detail = nullptr);

// The path is present only if this call published the failure archive.
[[nodiscard]] std::optional<std::filesystem::path> RecordPassiveSimulationFailure(
    const std::filesystem::path& output_directory, const PassiveSimulationInputs& inputs,
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state, const IntegrationFailure& failure);

}  // namespace orvd::vehicle_simulation
