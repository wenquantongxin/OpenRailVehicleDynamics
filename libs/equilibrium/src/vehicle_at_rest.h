#pragma once

#include <memory>
#include <optional>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::equilibrium::internal {

[[nodiscard]] double TotalWeight(const configuration::MechanicalAssemblyInput& input);

// What the search for a state starts from: the stated pose and nominal forces, with
// velocities and internal states of zero.
struct VehicleAtRest {
    explicit VehicleAtRest(const configuration::MechanicalAssemblyInput& stated);

    // To be returned in the state found.
    configuration::MechanicalAssemblyInput input;
    double total_weight;
    std::unique_ptr<configuration::AssembledVehicleSystem> assembled;
    std::optional<track_geometry::TrackGeometry> line;
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
    Eigen::VectorXd stated_velocities;  // generalized
};

}  // namespace orvd::equilibrium::internal
