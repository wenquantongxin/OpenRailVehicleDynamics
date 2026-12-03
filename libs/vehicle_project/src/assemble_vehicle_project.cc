#include "orvd/vehicle_project/assemble_vehicle_project.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "orvd/track_geometry/track_inertial_frame.h"
#include "orvd/vehicle_project/generate_assembly_inputs_from_vehicle_project.h"
#include "orvd/vehicle_project/vehicle_project_invariants.h"
#include "record_validation_error.h"
#include "track_initial_pose.h"
#include "vehicle_definition_validation.h"

namespace orvd::vehicle_project {
namespace {

void RequireMatchingProjectLine(const VehicleProject& project,
                                const track_geometry::TrackGeometry* line) {
    if (project.track.has_value() != (line != nullptr)) {
        throw std::invalid_argument(
            "vehicle project: the compiled line must match the project's reference frame");
    }
}

std::array<double, 2> LineRange(const track_geometry::TrackGeometry& line) {
    return {line.start_track_station_meters(), line.end_track_station_meters()};
}

void IncludeStation(std::array<double, 2>& range, double station) {
    range[0] = std::min(range[0], station);
    range[1] = std::max(range[1], station);
}

}  // namespace

ProjectMechanicalDeclaration::ProjectMechanicalDeclaration(const VehicleProject& project)
    : vehicle(GenerateVehicleDefinition(project)), project_(project) {
    configuration::internal::RequireVehicleDefinitionDeclarationInvariants(vehicle,
                                                                           "$.vehicle_definition");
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
    return configuration::AssembleVehicleSystem(vehicle, gravity_meters_per_second_squared,
                                                contact() ? &contact()->declaration : nullptr);
}

PlacedProjectInitialState PlaceProjectInitialState(const VehicleProject& project,
                                                   const track_geometry::TrackGeometry* line) {
    RequireMatchingProjectLine(project, line);
    const auto& state = project.initial_state;
    PlacedProjectInitialState placed{{{},
                                      state.revolute_joints,
                                      state.ball_rpy_joints,
                                      state.series_spring_viscous_dampers,
                                      state.point_to_point_series_spring_bilinear_dampers,
                                      state.translational_spring_dampers},
                                     std::nullopt};
    std::optional<configuration::internal::TrackLayoutZero> zero;
    if (project.track) {
        zero.emplace(project.track->vehicle_layout_reference_track_station_meters);
        placed.track_station_range_meters = LineRange(*line);
    }
    for (const auto& body : state.free_bodies) {
        configuration::FreeBodyInitialPose pose{body.body_name, body.position_meters,
                                                body.rotation_reference_from_body};
        const auto& velocity =
            body.body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second;
        const auto& angular =
            body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second;
        if (project.track) {
            auto located = zero->Locate(std::move(pose));
            IncludeStation(*placed.track_station_range_meters, located.station_meters);
            placed.mechanical.free_bodies.push_back(located.PlaceOn(*line, velocity, angular));
        } else {
            placed.mechanical.free_bodies.push_back({std::move(pose), velocity, angular});
        }
    }
    return placed;
}

AssembledVehicleProject::AssembledVehicleProject(WithoutContact mechanical)
    : assembly_(std::move(mechanical)) {}
AssembledVehicleProject::AssembledVehicleProject(
    std::unique_ptr<configuration::AssembledVehicleContactScenario> contact)
    : assembly_(std::move(contact)) {}

const configuration::AssembledVehicleSystem& AssembledVehicleProject::vehicle_system() const {
    if (const auto* mechanical = std::get_if<WithoutContact>(&assembly_))
        return *mechanical->system;
    return std::get<std::unique_ptr<configuration::AssembledVehicleContactScenario>>(assembly_)
        ->vehicle_system();
}

system_assembly::SystemRuntimeContext* AssembledVehicleProject::owned_context() const {
    if (const auto* mechanical = std::get_if<WithoutContact>(&assembly_))
        return mechanical->context.get();
    return &std::get<std::unique_ptr<configuration::AssembledVehicleContactScenario>>(assembly_)
                ->initial_context()
                .context();
}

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

std::optional<std::array<double, 2>> AssembledVehicleProject::initial_track_station_range_meters()
    const {
    if (const auto* mechanical = std::get_if<WithoutContact>(&assembly_))
        return mechanical->track_station_range_meters;
    const auto& scenario =
        *std::get<std::unique_ptr<configuration::AssembledVehicleContactScenario>>(assembly_);
    auto range = LineRange(scenario.vehicle_system().contact_force_plan()->track_geometry());
    for (const auto& body : scenario.initial_context().body_placements())
        IncludeStation(range, body.track_station_meters);
    return range;
}

AssembledVehicleProject ProjectMechanicalDeclaration::AssembleInitialState(
    const track_geometry::TrackGeometry* line,
    const configuration::WheelProfileSource& wheel_profile_source,
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity) const {
    const bool declares_irregularity =
        project_.track && !std::holds_alternative<std::monostate>(project_.track->irregularity);
    if (declares_irregularity != static_cast<bool>(irregularity))
        throw std::invalid_argument(
            "vehicle project: the resolved irregularity field must match $.track.irregularity");
    const double gravity = RequireProjectGravity(project_);
    if (const auto* record = contact()) {
        const auto startup = GenerateResolvedStartupState(project_);
        RequireMatchingProjectLine(project_, line);
        const auto& track = project_.track.value();
        return AssembledVehicleProject(configuration::AssembleVehicleContactScenario(
            vehicle, startup, *record, *line, wheel_profile_source, track.cross_section,
            track.vehicle_layout_reference_track_station_meters, std::move(irregularity)));
    }
    const auto placed = PlaceProjectInitialState(project_, line);
    auto system = AssembleMechanics(gravity);
    auto context = placed.mechanical.MakeInitialRuntimeContext(*system);
    return AssembledVehicleProject(AssembledVehicleProject::WithoutContact{
        std::move(system), std::move(context), placed.track_station_range_meters});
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
