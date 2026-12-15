#pragma once

// What the solutions start from: a vehicle that stands in its stated pose.

#include <memory>
#include <optional>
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

// A vehicle in its stated pose on its track as designed, together with the input
// to be returned for it. There, series forces and the rail offset are zero, and
// the wheel loads are still missing.
struct VehicleOnTrack {
    explicit VehicleOnTrack(const configuration::MechanicalAssemblyInput& stated);

    configuration::MechanicalAssemblyInput input;
    double total_weight;
    std::unique_ptr<configuration::AssembledVehicleSystem> assembled;
    std::optional<track_geometry::TrackGeometry> line;
    std::unique_ptr<system_assembly::SystemRuntimeContext> context;
};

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
