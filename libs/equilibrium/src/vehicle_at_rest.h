#pragma once

#include <memory>
#include <optional>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::equilibrium::internal {

[[nodiscard]] double TotalWeight(const configuration::MechanicalAssemblyInput& input);

// What the search for a state starts from: a vehicle that stands in its stated pose
// on its track as designed, without internal forces.
struct VehicleAtRest {
    explicit VehicleAtRest(const configuration::MechanicalAssemblyInput& stated);

    // To be returned in the state found. It has a zero rail offset already.
    configuration::MechanicalAssemblyInput input;
    double total_weight;
    std::unique_ptr<configuration::AssembledVehicleSystem> assembled;
    std::optional<track_geometry::TrackGeometry> line;
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
    Eigen::VectorXd stated_velocities;  // generalized
};

}  // namespace orvd::equilibrium::internal
