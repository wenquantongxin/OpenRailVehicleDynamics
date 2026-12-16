#pragma once

// The wheels of a vehicle. All that the solvers know of its contact with the ground
// is here.

#include <Eigen/Core>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_mechanical_system.h"

namespace orvd::equilibrium::internal {

// A body that rolls. Its axle points to the left in its own axes, so that it turns
// forward at a positive speed.
struct Wheel {
    std::string body_name;
    Eigen::Vector3d axle;
    double nominal_radius_meters;
    // The joint an independent wheel turns in. A wheelset is free.
    std::optional<std::string> joint_name;
};

// Where the ground carries a wheel: by a force straight up through a point of its
// axle. A wheelset is one body with two of them.
struct WheelSupport {
    std::string body_name;
    Eigen::Vector3d point_in_body;
    Eigen::Vector3d up_in_world;
};

// All in the order of their declaration.
[[nodiscard]] std::vector<Wheel> CollectWheels(const configuration::MechanicalAssemblyInput& input);
[[nodiscard]] std::vector<WheelSupport> CollectWheelSupports(
    const configuration::MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line);
[[nodiscard]] std::vector<double> CalcWheelLoads(
    const configuration::AssembledVehicleSystem& assembled,
    system_assembly::SystemRuntimeContext& context);

// States the load of every support in the records of the wheel pairs.
void RecordWheelLoads(std::span<const double> loads, configuration::MechanicalAssemblyInput& input);

// Throws SolutionNotFound for a wheel that is not pushed up. Up to 1e-12 of the total
// weight is taken for rounding.
void RequireLoadedWheels(std::span<const double> loads, double total_weight,
                         const configuration::MechanicalAssemblyInput& input);

// The direction of the track, which has to be the same, with the same grade and
// superelevation, wherever a body stands.
[[nodiscard]] Eigen::Vector3d CalcTrackDirection(
    const configuration::MechanicalAssemblyInput& input, const track_geometry::TrackGeometry& line);

// A tyre has no force law at rest.
void RequireNoTyres(const configuration::MechanicalAssemblyInput& input);

}  // namespace orvd::equilibrium::internal
