#include "orvd/vehicle_simulation/passive_contact_observations.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "orvd/configuration/assembled_vehicle_contact_scenario.h"
#include "orvd/scene_observation/track_heading.h"
#include "simulation_result_stream.h"

namespace orvd::vehicle_simulation {
namespace {
using Clock = std::chrono::steady_clock;
using forces::WheelRailContactInterfaceObservation;
using multibody_model::AppliedBodyWrench;
using track_geometry::TrackStationRegion;

ContactInterfaceSample SummarizeInterfaceObservation(
    const WheelRailContactInterfaceObservation& source) {
    ContactInterfaceSample summary;
    summary.contact_patch_count = source.contact_patch_count;
    summary.rail_profile_reference_marker_track_station_meters =
        source.rail_profile_reference_marker_track_station_meters;
    summary.vertical_support_force_on_wheel_newtons =
        source.vertical_support_force_on_wheel_newtons;
    summary.normal_force_newtons = source.normal_force_newtons;
    summary.total_force_on_wheel_in_carrier_track_frame_newtons =
        source.total_force_on_wheel_in_carrier_track_frame_newtons;
    for (std::size_t patch = 0; patch < source.contact_patch_count; ++patch) {
        if (patch == 0 ||
            source.patches[patch].normal_force_newtons >
            source.patches[static_cast<std::size_t>(
                summary.primary_patch_ordinal)]
                    .normal_force_newtons) {
            summary.primary_patch_ordinal = static_cast<int>(patch);
        }
    }
    if (source.contact_patch_count != 0) {
        const auto& primary = source.patches[static_cast<std::size_t>(
            summary.primary_patch_ordinal)];
        summary.primary_patch_normal_force_newtons =
            primary.normal_force_newtons;
        summary
            .primary_patch_longitudinal_force_on_wheel_in_contact_frame_newtons =
            primary.longitudinal_force_on_wheel_in_contact_frame_newtons;
        summary.primary_patch_lateral_force_on_wheel_in_contact_frame_newtons =
            primary.lateral_force_on_wheel_in_contact_frame_newtons;
    }
    return summary;
}

struct ProjectionHistory final {
    double station_seed_meters{};
};

void RequireFinite(double value, std::string_view name) {
    if (!std::isfinite(value)) {
        RejectSimulationResult(std::string(name) + " is not finite");
    }
}

void RequireFinite(const Eigen::Vector3d& value, std::string_view name) {
    if (!value.allFinite()) {
        RejectSimulationResult(std::string(name) + " is not finite");
    }
}

[[nodiscard]] double InitialBodyTrackStation(std::span<const configuration::ResolvedBodyPlacement> placements,
                                             std::string_view body_name) {
    for (const auto& placement : placements) {
        if (placement.body_name == body_name)
            return placement.track_station_meters;
    }
    RejectSimulationResult("representative body has no initial station: " + std::string(body_name));
}

[[nodiscard]] double ProjectBodyOriginForObservation(
    const configuration::AssembledVehicleSystem& assembled,
    const Eigen::Vector3d& body_origin_in_inertial_meters,
    ProjectionHistory* history) {
    const auto projection = assembled.contact_force_plan()
                                ->track_geometry()
                                .ProjectPointOntoSeededBranch(
                                    body_origin_in_inertial_meters,
                                    history->station_seed_meters);
    history->station_seed_meters = projection.track_station_meters();
    return history->station_seed_meters;
}

[[nodiscard]] BodyTrackSample ObserveCarrier(
    const configuration::AssembledVehicleSystem& assembled,
    const multibody_model::MultibodyEvaluationContext& context,
    multibody_model::RigidBodyHandle body, double track_station_meters,
    multibody_model::RigidBodyHandle wheel_body, const Eigen::Vector3d& spin_axis_in_body) {
    const auto* contact_plan = assembled.contact_force_plan();
    const auto track =
        contact_plan->track_geometry().EvaluateTrackFrame(track_station_meters);
    const auto body_pose = assembled.model().CalcPoseInWorld(context, body);
    const Eigen::Matrix3d rotation_track_from_inertial =
        track.pose().rotation_inertial_from_track().transpose();
    const Eigen::Vector3d origin_in_track =
        rotation_track_from_inertial *
        (body_pose.translation() -
         track.pose().origin_in_inertial_meters());
    const Eigen::Vector3d axle_in_track = rotation_track_from_inertial *
        assembled.model().CalcPoseInWorld(context, wheel_body).rotation() *
        spin_axis_in_body;
    BodyTrackSample observation{
        track_station_meters, origin_in_track.y(),
        scene_observation::AxleHeadingRadians(axle_in_track)};
    RequireFinite(observation.lateral_meters, "wheelset lateral position");
    RequireFinite(observation.yaw_radians, "wheelset yaw");
    return observation;
}

[[nodiscard]] BodyTrackSample ObserveRepresentativeBody(
    const configuration::AssembledVehicleSystem& assembled,
    const multibody_model::MultibodyEvaluationContext& context,
    multibody_model::RigidBodyHandle body, ProjectionHistory* history) {
    const auto* contact_plan = assembled.contact_force_plan();
    const auto body_pose = assembled.model().CalcPoseInWorld(context, body);
    const double track_station_meters = ProjectBodyOriginForObservation(
        assembled, body_pose.translation(), history);
    const auto track = contact_plan->track_geometry().EvaluateTrackFrame(
        track_station_meters);
    const Eigen::Matrix3d rotation_track_from_inertial =
        track.pose().rotation_inertial_from_track().transpose();
    const Eigen::Vector3d origin_in_track =
        rotation_track_from_inertial *
        (body_pose.translation() -
         track.pose().origin_in_inertial_meters());
    const Eigen::Vector3d forward_in_track =
        rotation_track_from_inertial * body_pose.rotation().col(0);
    BodyTrackSample observation{
        track_station_meters, origin_in_track.y(),
        scene_observation::ForwardHeadingRadians(forward_in_track)};
    RequireFinite(observation.track_station_meters,
                  "representative-body station");
    RequireFinite(observation.lateral_meters,
                  "representative-body lateral position");
    RequireFinite(observation.yaw_radians, "representative-body yaw");
    return observation;
}
void RecordBoundaryUse(
    const configuration::AssembledVehicleSystem& assembled,
    const VehicleContactSample& observation, TrackBoundaryUse* before,
    TrackBoundaryUse* after) {
    const auto* plan = assembled.contact_force_plan();
    const auto& line = plan->track_geometry();
    for (std::size_t carrier = 0; carrier < observation.carriers.size();
         ++carrier) {
        const double station = observation.carriers[carrier].track_station_meters;
        const TrackStationRegion region = line.ClassifyTrackStation(station);
        TrackBoundaryUse* destination = nullptr;
        double boundary{};
        if (region == TrackStationRegion::kBeforeDefinedInterval) {
            destination = before;
            boundary = line.start_track_station_meters();
        } else if (region == TrackStationRegion::kAfterDefinedInterval) {
            destination = after;
            boundary = line.end_track_station_meters();
        }
        if (destination != nullptr && !destination->observed) {
            destination->observed = true;
            destination->carrier_name =
                std::string(plan->carrier_name(static_cast<int>(carrier)));
            destination->sample_index = observation.sample_index;
            destination->track_station_meters = station;
            destination->definition_boundary_meters = boundary;
        }
    }
}

}  // namespace

PassiveContactObservationPlan::PassiveContactObservationPlan(
    const configuration::AssembledVehicleContactScenario& scenario,
    std::span<const std::string> representative_body_names)
    : assembled_(scenario.vehicle_system()),
      topology_(scene_observation::DescribeSceneTopology(assembled_.model(), assembled_.contact_force_plan())),
      representative_names_(representative_body_names.begin(), representative_body_names.end()) {
    const auto& assembled = assembled_;
    const auto carrier_count = static_cast<std::size_t>(assembled.contact_force_plan()->carrier_count());
    carriers_.reserve(carrier_count);
    for (std::size_t carrier = 0; carrier < carrier_count; ++carrier) {
        const auto& name = assembled.contact_force_plan()->carrier_definition(
            static_cast<int>(carrier)).body_name;
        const scene_observation::SceneWheelPlacement* selected = nullptr;
        for (const auto& wheel : topology_.wheel_placements) {
            if (wheel.carrier_body_name != name) continue;
            if (!selected || wheel.side == wheel_rail_contact::WheelSide::kLeft) selected = &wheel;
            if (wheel.side == wheel_rail_contact::WheelSide::kLeft) break;
        }
        if (!selected) RejectSimulationResult("carrier has no wheel placement: " + name);
        carriers_.push_back({assembled.model().GetRigidBodyByName(name),
                             assembled.model().GetRigidBodyByName(selected->wheel_body_name),
                             selected->spin_axis_in_wheel_body_frame});
    }
    representative_bodies_.reserve(representative_body_names.size());
    representative_stations_.reserve(representative_body_names.size());
    for (const auto& name : representative_body_names) {
        representative_bodies_.push_back(assembled.model().GetRigidBodyByName(name));
        representative_stations_.push_back(InitialBodyTrackStation(scenario.initial_context().body_placements(), name));
    }
}

PassiveContactSamples::PassiveContactSamples(const configuration::AssembledVehicleSystem& system,
                                           std::span<const std::string> body_names)
    : assembled_(system), representative_body_names_(body_names.begin(), body_names.end()) {}

PassiveContactSamples PassiveContactObservationPlan::Replay(
    const system_assembly::SystemRuntimeContext& accepted,
    const configuration::SimulationSampleClock& sample_clock,
    std::span<const double> sample_times, const Eigen::Ref<const Eigen::MatrixXd>& dense_states,
    const std::function<void(const VehicleContactSample&,
                             const multibody_model::MultibodyEvaluationContext&)>& consume_sample) const {
    const auto& assembled = assembled_;
    if (sample_times.size() != sample_clock.sample_count() ||
        dense_states.cols() != static_cast<Eigen::Index>(sample_clock.sample_count())) {
        throw std::invalid_argument("contact observations require one time and state per sample-clock tick");
    }
    PassiveContactSamples samples(assembled, representative_names_);
    const auto carrier_count = carriers_.size();
    const auto interface_count = static_cast<std::size_t>(assembled.contact_force_plan()->interface_count());
    const auto linear_count = static_cast<std::size_t>(
        assembled.force_plan().point_to_point_linear_spring_damper_count());
    const auto hysteretic_count =
        static_cast<std::size_t>(assembled.force_plan().point_to_point_hysteretic_spring_count());
    auto observation_context = assembled.system().CreateDefaultRuntimeContext(0.0);
    assembled.system().CopyContextLocalData(
        accepted, *observation_context);
    auto contact_workspace = assembled.contact_force_plan()->CreateWorkspace();
    std::vector<AppliedBodyWrench> contact_wrenches(
        static_cast<std::size_t>(
            assembled.contact_force_plan()->body_wrench_count()));
    std::vector<WheelRailContactInterfaceObservation> interface_observations(interface_count);
    std::vector<ProjectionHistory> carrier_projection_histories(carrier_count);
    for (std::size_t index = 0; index < carrier_projection_histories.size();
         ++index) {
        carrier_projection_histories[index].station_seed_meters =
            assembled.contact_force_plan()->initial_projection_station_meters(
                static_cast<int>(index));
    }

    std::vector<ProjectionHistory> representative_body_projection_histories;
    representative_body_projection_histories.reserve(representative_stations_.size());
    for (double station : representative_stations_) {
        representative_body_projection_histories.push_back({station});
    }
    samples.observations_.resize(sample_clock.sample_count());
    for (auto& observation : samples.observations_) {
        observation.carriers.resize(carrier_count);
        observation.interfaces.resize(interface_count);
        observation.representative_bodies.resize(representative_bodies_.size());
    }
    samples.linear_observations_.resize(
        sample_clock.sample_count() * linear_count);
    samples.hysteretic_observations_.resize(
        sample_clock.sample_count() * hysteretic_count);
    samples.patch_observations_.reserve(sample_clock.sample_count() * interface_count);
    std::vector<std::size_t> current_zero_contact_runs(interface_count);
    samples.longest_zero_contact_runs.resize(interface_count);
    auto pending_carrier_projection_histories = carrier_projection_histories;
    auto pending_representative_body_projection_histories =
        representative_body_projection_histories;
    std::vector<double> station_hints(carrier_count);
    const Clock::time_point observation_begin = Clock::now();
    for (std::size_t sample = 0; sample < sample_clock.sample_count(); ++sample) {
        const double time_seconds = sample_times[sample];
        assembled.system().SetTimeAndContinuousState(
            *observation_context, time_seconds,
            dense_states.col(static_cast<Eigen::Index>(sample)));
        auto projection_component =
            assembled.system().GetMultibodyComponentView(
            *observation_context, assembled.system().multibody_component());

        pending_carrier_projection_histories = carrier_projection_histories;
        for (std::size_t carrier = 0; carrier < carrier_count; ++carrier) {
            const Eigen::Vector3d body_origin_in_inertial_meters =
                assembled.model()
                    .CalcPoseInWorld(projection_component.context(),
                                     carriers_[carrier].body)
                    .translation();
            station_hints[carrier] = ProjectBodyOriginForObservation(
                assembled, body_origin_in_inertial_meters,
                &pending_carrier_projection_histories[carrier]);
        }
        assembled.system().SetTimeContinuousStateAndWheelRailProjectionHints(
            *observation_context, time_seconds,
            dense_states.col(static_cast<Eigen::Index>(sample)),
            station_hints);
        carrier_projection_histories =
            pending_carrier_projection_histories;
        auto component = assembled.system().GetMultibodyComponentView(
            *observation_context, assembled.system().multibody_component());

        assembled.contact_force_plan()->CalcAppliedForcesAndObservations(
            component.context(), *contact_workspace,
            station_hints,
            contact_wrenches, interface_observations);

        auto& observation = samples.observations_[sample];
        if (linear_count != 0) {
            assembled.force_plan().CalcPointToPointLinearSpringDamperObservations(
                component.context(),
                std::span(samples.linear_observations_).subspan(sample * linear_count, linear_count));
        }
        if (hysteretic_count != 0) {
            assembled.force_plan().CalcPointToPointHystereticSpringObservations(
                component.context(), std::span(samples.hysteretic_observations_)
                                         .subspan(sample * hysteretic_count, hysteretic_count));
        }
        observation.sample_index = static_cast<std::uint64_t>(sample);
        observation.time_nanoseconds = sample_clock.TargetTimeNanoseconds(
            static_cast<std::uint64_t>(sample));
        observation.time_seconds = time_seconds;
        for (std::size_t carrier = 0; carrier < carrier_count; ++carrier) {
            observation.carriers[carrier] = ObserveCarrier(
                assembled, component.context(), carriers_[carrier].body,
                station_hints[carrier], carriers_[carrier].wheel_body, carriers_[carrier].spin_axis_in_body);
        }
        for (std::size_t interface = 0; interface < interface_count; ++interface) {
            observation.interfaces[interface] =
                SummarizeInterfaceObservation(
                    interface_observations[interface]);
            for (std::size_t patch = 0;
                 patch < interface_observations[interface].contact_patch_count;
                 ++patch) {
                samples.patch_observations_.push_back(PassiveContactSamples::ContactPatchSample{
                    static_cast<std::uint64_t>(sample),
                    observation.time_nanoseconds, observation.time_seconds,
                    interface, patch,
                    interface_observations[interface].patches[patch]});
            }
        }
        pending_representative_body_projection_histories = representative_body_projection_histories;
        for (std::size_t body = 0; body < representative_bodies_.size(); ++body) {
            observation.representative_bodies[body] =
                ObserveRepresentativeBody(
                    assembled, component.context(),
                    representative_bodies_[body],
                    &pending_representative_body_projection_histories[body]);
        }
        representative_body_projection_histories =
            pending_representative_body_projection_histories;
        for (std::size_t interface = 0; interface < interface_count; ++interface) {
            const auto& value = observation.interfaces[interface];
            RequireFinite(
                value.rail_profile_reference_marker_track_station_meters,
                "rail-profile reference track station");
            RequireFinite(value.vertical_support_force_on_wheel_newtons,
                          "wheel vertical support force");
            RequireFinite(value.normal_force_newtons,
                          "wheel normal force");
            RequireFinite(
                value.total_force_on_wheel_in_carrier_track_frame_newtons,
                          "total wheel force in Track-T");
            RequireFinite(value.primary_patch_normal_force_newtons,
                          "primary-patch normal force");
            RequireFinite(
                value
                    .primary_patch_longitudinal_force_on_wheel_in_contact_frame_newtons,
                "primary-patch longitudinal force");
            RequireFinite(
                value
                    .primary_patch_lateral_force_on_wheel_in_contact_frame_newtons,
                "primary-patch lateral force");
            if (value.contact_patch_count == 0) {
                ++current_zero_contact_runs[interface];
                samples.longest_zero_contact_runs[interface] = std::max(
                    samples.longest_zero_contact_runs[interface],
                    current_zero_contact_runs[interface]);
            } else {
                current_zero_contact_runs[interface] = 0;
            }
        }
        RecordBoundaryUse(assembled, observation,
                          &samples.before_definition_interval,
                          &samples.after_definition_interval);
        if (consume_sample) {
            consume_sample(observation, component.context());
        }
    }
    samples.observation_wall_seconds =
        std::chrono::duration<double>(Clock::now() - observation_begin).count();
    return samples;
}

}  // namespace orvd::vehicle_simulation
