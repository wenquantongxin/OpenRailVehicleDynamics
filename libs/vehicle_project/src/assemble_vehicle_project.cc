#include "orvd/vehicle_project/assemble_vehicle_project.h"

#include <algorithm>
#include <utility>

#include "orvd/track_geometry/track_inertial_frame.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "orvd/vehicle_project/vehicle_project_initial_state.h"
#include "record_validation_error.h"
#include "project_assembly_declarations.h"

namespace orvd::vehicle_project {
namespace {

template <typename Assemble>
auto WithProjectLocations(const configuration::MechanicalAssemblyInput& input, Assemble assemble) {
    try {
        return assemble(input);
    } catch (const forces::ForceElementValidationError& error) {
        internal::ThrowProjectForceRefusal(input, error);
    } catch (const configuration::internal::RecordValidationError<>& error) {
        if (error.field_name == "reference_frame")
            throw configuration::internal::RecordValidationError(
                typeid(FreeBodyInitialState), error.record_name,
                std::string(error.what()) + " at $.model.initial_state.reference_frame", error.field_name);
        throw;
    }
}

std::optional<std::array<double, 2>> StationRange(
    const track_geometry::TrackGeometry* line,
    const std::vector<configuration::ResolvedBodyPlacement>& bodies) {
    if (!line)
        return {};
    std::array range{line->start_track_station_meters(), line->end_track_station_meters()};
    for (const auto& body : bodies) {
        range[0] = std::min(range[0], body.track_station_meters);
        range[1] = std::max(range[1], body.track_station_meters);
    }
    return range;
}

}  // namespace

ProjectMechanicalDeclaration::ProjectMechanicalDeclaration(const VehicleProject& project)
    : vehicle(GenerateVehicleDefinition(project)), project_(project) {
    if (std::holds_alternative<configuration::VehicleContactDeclaration>(project.unpaired_contact))
        throw std::invalid_argument("$.run.contact: contact settings are required for the declared contact");
    // A leaf's declaration is self-contained. Parent endpoints are checked in the
    // complete namespace by ResolveProjectAssemblyInput.
    if (project.subsystems.empty())
        internal::RequireMechanicalDeclaration(vehicle, contact() ? &contact()->declaration : nullptr, {});
}

const configuration::VehicleContactRecord* ProjectMechanicalDeclaration::contact() const {
    return project_.contact_record ? &project_.contact_record->definition : nullptr;
}

double RequireProjectGravity(const VehicleProject& project) {
    if (!project.gravitational_acceleration_meters_per_second_squared) {
        throw configuration::internal::RecordValidationError(
            typeid(project), {}, "the project states no gravitational acceleration",
            "gravitational_acceleration_meters_per_second_squared");
    }
    track_geometry::RequireValidGravityMagnitude(
        *project.gravitational_acceleration_meters_per_second_squared);
    return *project.gravitational_acceleration_meters_per_second_squared;
}

std::unique_ptr<configuration::AssembledVehicleSystem>
ProjectMechanicalDeclaration::AssembleMechanics(double gravity_meters_per_second_squared) const {
    return WithProjectLocations(
        internal::ResolveProjectMechanicalDeclarations(ProjectModel(project_), gravity_meters_per_second_squared),
        configuration::AssembleMechanicalDeclaration);
}

PlacedProjectInitialState PlaceProjectInitialState(const VehicleProject& project,
                                                   const track_geometry::TrackGeometry* line) {
    PlacedProjectInitialState placed;
    placed.assembly_input = internal::ResolveInitializedModel(ProjectModel(project));
    placed.mechanical = WithProjectLocations(placed.assembly_input, [&](const auto& input) {
        return configuration::PlaceMechanicalInitialState(input, line, placed.body_placements);
    });
    placed.track_station_range_meters = StationRange(line, placed.body_placements);
    return placed;
}

AssembledVehicleProject::AssembledVehicleProject(configuration::MechanicalAssemblyInput input,
                                                 const std::filesystem::path& data_root,
                                                 const track_geometry::TrackGeometry* line)
    : input_(std::move(input)),
      assembled_(WithProjectLocations(input_, [&](const auto& declarations) {
          return configuration::AssembleMechanicalSystem(declarations, data_root);
      })),
      track_range_(StationRange(line, body_placements())) {}

std::unique_ptr<system_assembly::SystemRuntimeContext> AssembledVehicleProject::CreateRunContext()
    const {
    const auto& system = vehicle_system().system();
    const auto& initial = initial_context();
    auto run = system.CreateDefaultRuntimeContext(initial.time_seconds());
    Eigen::VectorXd state(system.continuous_state_size());
    system.CopyContinuousState(initial, state);
    system.SetTimeContinuousStateAndWheelRailProjectionHints(
        *run, initial.time_seconds(), state, initial.wheel_rail_projection_station_hints_meters());
    system.CopyContextLocalData(initial, *run);
    return run;
}

AssembledVehicleProject ProjectMechanicalDeclaration::AssembleInitialState(
    const track_geometry::TrackGeometry* line,
    const std::filesystem::path& data_root,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) const {
    if (project_.contact_record)
        RequireTrackForContactStartup(project_);
    auto run = ProjectRun(project_, RequireProjectGravity(project_));
    if (run.contact)
        internal::RequireProjectContactRunIdentifiers(run);
    auto input = ResolveProjectAssemblyInput({ProjectModel(project_), std::move(run), {}},
                                             std::move(irregularity));
    return AssembledVehicleProject(std::move(input), data_root, line);
}

AssembledVehicleProject AssembleVehicleProject(
    const VehicleProject& project, const std::filesystem::path& data_root,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) {
    RequireVehicleProjectInvariants(project);
    const ProjectMechanicalDeclaration declaration(project);
    std::optional<track_geometry::TrackGeometry> line;
    if (project.track)
        line.emplace(configuration::BuildTrackGeometry(project.track->geometry));
    return declaration.AssembleInitialState(line ? &*line : nullptr, data_root,
                                            std::move(irregularity));
}

}  // namespace orvd::vehicle_project
