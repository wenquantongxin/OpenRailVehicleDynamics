#pragma once

#include <filesystem>
#include <span>

#include <Eigen/Core>
#include <nlohmann/json_fwd.hpp>

namespace orvd::configuration {
class AssembledVehicleSystem;
class SimulationSampleClock;
}

namespace orvd::forces {
class WheelRailContactForcePlan;
}

namespace orvd::system_assembly {
class SystemInstance;
}

namespace orvd::vehicle_simulation {

struct PassiveSimulationInputs;

[[nodiscard]] nlohmann::json PassiveRunMetadata(
    const PassiveSimulationInputs& inputs, const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state);
[[nodiscard]] nlohmann::json ContactObservationColumns(const forces::WheelRailContactForcePlan& contact);
[[nodiscard]] nlohmann::json ContinuousStateLayout(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Ref<const Eigen::VectorXd>& initial_state);
[[nodiscard]] nlohmann::json ContinuousStateObservationContract(
    const configuration::SimulationSampleClock& clock);
[[nodiscard]] nlohmann::json WriteMechanicalObservations(
    const std::filesystem::path& directory, const system_assembly::SystemInstance& system,
    const configuration::SimulationSampleClock& clock, std::span<const double> sample_times,
    const Eigen::Ref<const Eigen::MatrixXd>& states);

}  // namespace orvd::vehicle_simulation
