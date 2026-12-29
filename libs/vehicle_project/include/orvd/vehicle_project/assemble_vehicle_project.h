#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>

#include "orvd/configuration/assemble_mechanical_system.h"
#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project {

class AssembledVehicleProject;

// Declaration and gravity are independent stages: an unfinished project can report both.
// The declaration is used while its source project is alive and unedited.
struct ProjectMechanicalDeclaration {
    explicit ProjectMechanicalDeclaration(const VehicleProject& project);
    ProjectMechanicalDeclaration(const VehicleProject&&) = delete;

    const configuration::VehicleDefinition vehicle;
    [[nodiscard]] const configuration::VehicleContactRecord* contact() const;

    [[nodiscard]] std::unique_ptr<configuration::AssembledVehicleSystem> AssembleMechanics(
        double gravity_meters_per_second_squared) const;

    [[nodiscard]] AssembledVehicleProject AssembleInitialState(
        const track_geometry::TrackGeometry* line,
        std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) const;

  private:
    const VehicleProject& project_;
};

[[nodiscard]] double RequireProjectGravity(const VehicleProject& project);

struct PlacedProjectInitialState {
    configuration::MechanicalAssemblyInput assembly_input;
    configuration::MechanicalInitialState mechanical;
    std::vector<configuration::ResolvedBodyPlacement> body_placements;
    // The declared line extended to include all initial body stations. Absent in world coordinates.
    std::optional<std::array<double, 2>> track_station_range_meters;
};

// A compiled line is required exactly when the project declares a track.
[[nodiscard]] PlacedProjectInitialState PlaceProjectInitialState(
    const VehicleProject& project, const track_geometry::TrackGeometry* line);

// The checked system and context retain the same lifetime. The resolved input keeps
// the declarations and their original object addresses for inspection and output.
class AssembledVehicleProject {
  public:
    [[nodiscard]] const configuration::AssembledVehicleSystem& vehicle_system() const {
        return *assembled_.vehicle_system;
    }
    [[nodiscard]] const configuration::MechanicalAssemblyInput& assembly_input() const {
        return input_;
    }
    [[nodiscard]] const auto& body_placements() const { return assembled_.body_placements; }
    [[nodiscard]] const auto& wheel_pair_placements() const { return assembled_.wheel_pair_placements; }
    [[nodiscard]] system_assembly::SystemRuntimeContext& initial_context() {
        return *assembled_.initial_context;
    }
    [[nodiscard]] const system_assembly::SystemRuntimeContext& initial_context() const {
        return *assembled_.initial_context;
    }
    // Simulation settings can change while the checked mechanical assembly is reused.
    [[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> CreateRunContext(
        std::uint64_t core_count) const;
    // As in configuration::AssembledMechanicalSystem.
    [[nodiscard]] const std::optional<configuration::StartOnConstraints>& start_on_constraints()
        const {
        return assembled_.start_on_constraints;
    }
    [[nodiscard]] std::optional<std::array<double, 2>> initial_track_station_range_meters() const {
        return track_range_;
    }

    AssembledVehicleProject(AssembledVehicleProject&&) noexcept = default;
    AssembledVehicleProject& operator=(AssembledVehicleProject&&) = delete;

  private:
    friend struct ProjectMechanicalDeclaration;
    AssembledVehicleProject(configuration::MechanicalAssemblyInput input,
                            const track_geometry::TrackGeometry* line);
    configuration::MechanicalAssemblyInput input_;
    configuration::AssembledMechanicalSystem assembled_;
    std::optional<std::array<double, 2>> track_range_;
};

[[nodiscard]] AssembledVehicleProject AssembleVehicleProject(
    const VehicleProject& project,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity);

}  // namespace orvd::vehicle_project
