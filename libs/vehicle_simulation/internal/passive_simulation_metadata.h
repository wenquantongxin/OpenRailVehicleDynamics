#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json_fwd.hpp>

#include "orvd/vehicle_simulation/passive_contact_observations.h"

namespace orvd::configuration {
class AssembledVehicleSystem;
class SimulationSampleClock;
}

namespace orvd::forces {
class WheelRailContactForcePlan;
}

namespace orvd::system_assembly {
class CompiledSystemPlan;
class SystemInstance;
}

namespace orvd::vehicle_simulation {

[[nodiscard]] nlohmann::json WorldBodyObservationContract(const std::vector<std::string>& names);
[[nodiscard]] nlohmann::json PassiveRunMetadata(
    const PassiveSimulationInputs& inputs, const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state);
[[nodiscard]] nlohmann::json ContactObservationColumns(const forces::WheelRailContactForcePlan& contact);
[[nodiscard]] nlohmann::json ContinuousStateLayout(
    const system_assembly::SystemInstance& system,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state);
[[nodiscard]] nlohmann::json ContinuousStateObservationContract(
    const configuration::SimulationSampleClock& clock);

struct MechanicalObservations {
    std::vector<std::string> world_body_names;
    std::optional<PassiveContactSamples> wheel_rail;
};

void ApplySampleHeldInputs(const system_assembly::SystemInstance& system,
                           system_assembly::SystemRuntimeContext& context,
                           const SampleHeldInputs& inputs, std::size_t sample);

[[nodiscard]] MechanicalObservations WriteMechanicalObservations(
    const std::filesystem::path& directory, const system_assembly::SystemInstance& system,
    const system_assembly::CompiledSystemPlan& plan, const system_assembly::SystemRuntimeContext& accepted,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& states, const PassiveContactObservationPlan* wheel_rail = nullptr,
    const SampleHeldInputs& held_inputs_at_sample = {},
    std::span<const configuration::JointReactionOutput> joint_reactions = {});

}  // namespace orvd::vehicle_simulation
