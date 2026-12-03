#pragma once

#include <Eigen/Core>
#include <nlohmann/json_fwd.hpp>

namespace orvd::configuration {
class AssembledVehicleSystem;
class SimulationSampleClock;
}

namespace orvd::forces {
class WheelRailContactForcePlan;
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

}  // namespace orvd::vehicle_simulation
