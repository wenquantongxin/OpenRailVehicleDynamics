#pragma once

#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <variant>

#include "orvd/configuration/assembled_vehicle_contact_scenario.h"
#include "orvd/configuration/mechanical_initial_state.h"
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
        const configuration::WheelProfileSource& wheel_profile_source,
        std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) const;

  private:
    const VehicleProject& project_;
};

[[nodiscard]] double RequireProjectGravity(const VehicleProject& project);

struct PlacedProjectInitialState {
    configuration::MechanicalInitialState mechanical;
    // The declared line extended to include all initial body stations. Absent in world coordinates.
    std::optional<std::array<double, 2>> track_station_range_meters;
};

// A compiled line is required exactly when the project declares a track.
[[nodiscard]] PlacedProjectInitialState PlaceProjectInitialState(
    const VehicleProject& project, const track_geometry::TrackGeometry* line);

// Owns the system and its initialized context together. A contact scenario also owns the
// line, spatial field, projection anchors and contact personality used by its force plan.
class AssembledVehicleProject {
  public:
    [[nodiscard]] const configuration::AssembledVehicleSystem& vehicle_system() const;
    // Present when the checked assembly owns contact bindings and projection seeds.
    [[nodiscard]] const configuration::AssembledVehicleContactScenario* contact_scenario() const {
        const auto* contact =
            std::get_if<std::unique_ptr<configuration::AssembledVehicleContactScenario>>(&assembly_);
        return contact ? contact->get() : nullptr;
    }
    [[nodiscard]] system_assembly::SystemRuntimeContext& initial_context() {
        return *owned_context();
    }
    [[nodiscard]] const system_assembly::SystemRuntimeContext& initial_context() const {
        return *owned_context();
    }
    // A caller advancing a checked snapshot owns its context and keeps the snapshot intact.
    [[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> CreateRunContext() const;
    // Includes the declared line and all resolved free-body stations.
    [[nodiscard]] std::optional<std::array<double, 2>> initial_track_station_range_meters() const;

    AssembledVehicleProject(AssembledVehicleProject&&) noexcept = default;
    AssembledVehicleProject& operator=(AssembledVehicleProject&&) = delete;

  private:
    friend struct ProjectMechanicalDeclaration;
    [[nodiscard]] system_assembly::SystemRuntimeContext* owned_context() const;
    struct WithoutContact {
        std::unique_ptr<configuration::AssembledVehicleSystem> system;
        std::unique_ptr<system_assembly::SystemRuntimeContext> context;
        std::optional<std::array<double, 2>> track_station_range_meters;
    };
    explicit AssembledVehicleProject(WithoutContact mechanical);
    explicit AssembledVehicleProject(
        std::unique_ptr<configuration::AssembledVehicleContactScenario> contact);
    std::variant<WithoutContact, std::unique_ptr<configuration::AssembledVehicleContactScenario>>
        assembly_;
};

// Builds a single passive system using the caller's resolved spatial field. The wheel
// profile is loaded relative to data_root.
[[nodiscard]] AssembledVehicleProject AssembleVehicleProject(
    const VehicleProject& project, const std::filesystem::path& data_root,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity);

}  // namespace orvd::vehicle_project
