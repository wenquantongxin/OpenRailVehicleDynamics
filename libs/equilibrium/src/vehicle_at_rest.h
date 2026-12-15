#pragma once

// What the solutions for a vehicle at rest have in common.

#include <memory>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::equilibrium::internal {

[[nodiscard]] double TotalWeight(const configuration::MechanicalAssemblyInput& input);

// A tyre has no force law at rest.
void RequireNoTyres(const configuration::AssembledVehicleSystem& assembled);

// States a zero force for every series element, which is what they carry at rest.
[[nodiscard]] configuration::MechanicalAssemblyInput RelaxSeriesElements(
    configuration::MechanicalAssemblyInput input);

// The stated positions, series forces and nominal forces, with every rate zero.
// Appends the stations of the bodies placed along the line.
[[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> MakeContextWithoutRates(
    const configuration::MechanicalAssemblyInput& input,
    const configuration::AssembledVehicleSystem& assembled,
    const track_geometry::TrackGeometry* line,
    std::vector<configuration::ResolvedBodyPlacement>& placements);

// Refuses a wheel that is not pushed up. Up to 1e-12 of the total weight is
// taken for rounding.
void RequireSupport(const std::string& interface_name, double force, double total_weight);

// The address of the body or joint the coordinates belong to. One of each may
// share a solver name.
[[nodiscard]] std::string OwnerAddress(
    const configuration::MechanicalAssemblyInput& input,
    const multibody_model::MultibodyModel& model,
    const multibody_model::MechanicalCoordinateBlock& coordinates);

}  // namespace orvd::equilibrium::internal
