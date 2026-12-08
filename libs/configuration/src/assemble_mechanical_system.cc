#include "orvd/configuration/assemble_mechanical_system.h"

#include <unordered_map>
#include <utility>

#include "record_validation_error.h"
#include "resolved_startup_state_invariants.h"
#include "track_initial_pose.h"
#include "vehicle_instance_assembly.h"

namespace orvd::configuration {
namespace {

template <typename Row>
void AppendInitialRecords(const std::vector<Row>& source, std::string Row::* name,
                          std::vector<Row>& destination) {
    for (auto record : source) {
        record.*name = SolverObjectName(std::move(record.*name));
        destination.push_back(std::move(record));
    }
}

}  // namespace

MechanicalInitialState PlaceMechanicalInitialState(
    const MechanicalAssemblyInput& input, const track_geometry::TrackGeometry* line,
    std::vector<ResolvedBodyPlacement>& body_placements) {
    MechanicalInitialState initial;
    for (const auto& block : input.blocks) {
        for (const auto& state : block.free_bodies) {
            if (const auto* world = std::get_if<WorldBodyInitialState>(&state)) {
                auto& pose = initial.free_bodies.emplace_back(*world).world_pose;
                pose.body_name = SolverObjectName(std::move(pose.body_name));
            } else {
                const auto& body = std::get<FreeBodyStartupState>(state);
                if (!line)
                    throw internal::RecordValidationError(
                        typeid(body), body.body_name,
                        "free body '" + body.body_name +
                            "' uses track coordinates but the root has no track", "reference_frame");
                const auto name = SolverObjectName(body.body_name);
                body_placements.push_back({name, body.track_station_meters});
                initial.free_bodies.push_back(internal::PlaceBodyOnTrack(
                    {name, internal::TrackPositionOf(body), body.rotation_local_track_from_body},
                    *line,
                    body.body_origin_velocity_in_inertial_expressed_in_local_track_frame_meters_per_second,
                    body.body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second));
            }
        }
        AppendInitialRecords(block.revolute_joints, &RevoluteJointStartupState::joint_name,
                             initial.revolute_joints);
        AppendInitialRecords(block.ball_rpy_joints, &BallRpyJointStartupState::joint_name,
                             initial.ball_rpy_joints);
        AppendInitialRecords(block.prismatic_joints, &PrismaticJointInitialState::joint_name,
                             initial.prismatic_joints);
        AppendInitialRecords(block.series_spring_viscous_dampers,
                             &SeriesSpringViscousDamperForceState::element_name,
                             initial.series_spring_viscous_dampers);
        AppendInitialRecords(block.point_to_point_series_spring_bilinear_dampers,
                             &PointToPointSeriesSpringBilinearDamperForceState::element_name,
                             initial.point_to_point_series_spring_bilinear_dampers);
        AppendInitialRecords(block.tyre_lateral_forces, &TyreLateralForceInitialState::tyre_name,
                             initial.tyre_lateral_forces);
        AppendInitialRecords(block.translational_spring_dampers,
                             &TranslationalSpringDamperNominalForce::element_name,
                             initial.translational_spring_dampers);
    }

    return initial;
}

AssembledMechanicalSystem AssembleMechanicalSystem(const MechanicalAssemblyInput& input) {
    std::optional<track_geometry::TrackGeometry> line;
    if (input.track)
        line.emplace(BuildTrackGeometry(input.track->geometry));
    std::vector<ResolvedBodyPlacement> body_placements;
    auto initial = PlaceMechanicalInitialState(input, line ? &*line : nullptr, body_placements);

    std::unordered_map<std::string, const FreeBodyStartupState*> track_bodies;
    for (const auto& block : input.blocks) {
        for (const auto& state : block.free_bodies) {
            if (const auto* body = std::get_if<FreeBodyStartupState>(&state))
                track_bodies.emplace(body->body_name, body);
        }
    }
    auto system = internal::VehicleInstanceAssembler::BuildMechanicalSystem(
        input, std::move(line), track_bodies);
    // The state vector covers joint and internal force coordinates. Preloads and
    // wheel loads live outside it, but each declared element needs its own value.
    std::vector<std::string> declared_preloads, stated_preloads, carriers, stated_loads;
    const auto collect_preloads = [&](const VehicleDefinition& mechanics) {
        for (const auto& element : mechanics.translational_spring_dampers)
            declared_preloads.push_back(element.name);
    };
    std::vector<ResolvedWheelPairPlacement> wheel_pairs;
    for (const auto& block : input.blocks) {
        collect_preloads(block.mechanics);
        for (const auto& nominal : block.translational_spring_dampers)
            stated_preloads.push_back(nominal.element_name);
        if (block.contact) {
            for (const auto& carrier : block.contact->carriers)
                carriers.push_back(carrier.body_name);
        }
        for (const auto& target : block.wheel_pair_target_support_forces)
            stated_loads.push_back(target.station_reference_body_name);
    }
    collect_preloads(input.connections);
    internal::RequireMatchingInitialNames(stated_preloads, declared_preloads, "nominal force");
    internal::RequireMatchingInitialNames(stated_loads, carriers,
                                          "wheel-pair target support force");
    for (const auto& block : input.blocks) {
        for (const auto& target : block.wheel_pair_target_support_forces) {
            const auto& body = target.station_reference_body_name;
            internal::RequireWheelPairTargetSupport(target, "target loads for '" + body + "'");
            wheel_pairs.push_back(
                {SolverObjectName(body), track_bodies.at(body)->track_station_meters,
                 target.left_support_force_newtons, target.right_support_force_newtons});
        }
    }
    auto context = initial.MakeInitialRuntimeContext(*system);
    return {std::move(system), std::move(context), std::move(body_placements),
            std::move(wheel_pairs)};
}

}  // namespace orvd::configuration
