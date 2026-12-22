#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <iosfwd>
#include <span>
#include <string>
#include <vector>

#include "orvd/configuration/assemble_resolved_initial_context.h"
#include "orvd/configuration/simulation_sample_clock.h"
#include "orvd/forces/wheel_rail_contact_force_plan.h"
#include "orvd/scene_observation/body_state.h"
#include "orvd/scene_observation/scene_topology.h"
#include "orvd/vehicle_simulation/passive_simulation_archive.h"
#include "orvd/vehicle_simulation/spring_observations.h"

namespace orvd::vehicle_simulation {

struct BodyTrackSample final {
    double track_station_meters{};
    double lateral_meters{};
    double yaw_radians{};
};

struct ContactInterfaceSample final {
    std::size_t contact_patch_count{};
    double rail_profile_reference_marker_track_station_meters{};
    double vertical_support_force_on_wheel_newtons{};
    double normal_force_newtons{};
    Eigen::Vector3d total_force_on_wheel_in_carrier_track_frame_newtons{
        Eigen::Vector3d::Zero()};
    int primary_patch_ordinal{-1};
    double primary_patch_normal_force_newtons{};
    double primary_patch_longitudinal_force_on_wheel_in_contact_frame_newtons{};
    double primary_patch_lateral_force_on_wheel_in_contact_frame_newtons{};
};

struct VehicleContactSample final {
    std::uint64_t sample_index{};
    std::uint64_t time_nanoseconds{};
    double time_seconds{};
    std::vector<BodyTrackSample> carriers;
    std::vector<ContactInterfaceSample> interfaces;
    std::vector<BodyTrackSample> representative_bodies;
    std::vector<scene_observation::BodyState> world_bodies;
};

// The samples at which a replay asks the contact theory to keep the detail of
// its solutions, in ascending order, and who takes each interface's detail
// while the tables of that sample are gathered.
struct ContactDetailRequest final {
    std::span<const std::size_t> sample_indices;
    std::function<void(const VehicleContactSample& sample, std::size_t interface_ordinal,
                       const wheel_rail_contact::WheelContactDetail& detail)>
        consume;
};

struct TrackBoundaryUse final {
    bool observed{false};
    std::string carrier_name;
    std::uint64_t sample_index{};
    double track_station_meters{};
    double definition_boundary_meters{};
};

// Samples in clock order, with the first track-boundary crossings and contact gaps.
// The assembled system supplies the names used when writing the tables and must outlive them.
class PassiveContactSamples {
  public:
    TrackBoundaryUse before_definition_interval;
    TrackBoundaryUse after_definition_interval;
    std::vector<std::size_t> longest_zero_contact_runs;
    double observation_wall_seconds;

    [[nodiscard]] const auto& world_body_names() const { return world_body_names_; }
    // What the contact theory gave with each patch, beside the patch table. None
    // for a theory with nothing of its own.
    [[nodiscard]] std::span<const wheel_rail_contact::PatchObservationColumn> solver_patch_columns()
        const {
        return solver_patch_columns_;
    }
    void WriteTables(const std::filesystem::path& directory) const;

  private:
    friend class PassiveContactObservationPlan;
    PassiveContactSamples(const configuration::AssembledVehicleSystem& system, std::size_t sample_count,
                          std::span<const std::string> representative_body_names,
                          std::span<const std::string> world_body_names);
    struct ContactPatchSample final {
        std::uint64_t sample_index{};
        std::uint64_t time_nanoseconds{};
        double time_seconds{};
        std::size_t interface_ordinal{};
        std::size_t patch_ordinal{};
        forces::WheelRailContactPatchObservation patch;
    };

    void WritePatchObservation(std::ostream& output, const ContactPatchSample& observation) const;
    const configuration::AssembledVehicleSystem& assembled_;
    std::vector<std::string> representative_body_names_;
    std::vector<std::string> world_body_names_;
    std::vector<VehicleContactSample> observations_;
    std::vector<ContactPatchSample> patch_observations_;
    // For each row of the patch table: the moment of the rail on the wheel about
    // the contact point in the carrier track frame, then the theory's columns.
    std::span<const wheel_rail_contact::PatchObservationColumn> solver_patch_columns_;
    std::vector<double> solver_patch_values_;
    SpringObservationSamples springs_;
};

// Resolves the model bindings and initial projection seeds once. Each replay has its
// own observation context, separate from the accepted integration state.
class PassiveContactObservationPlan {
  public:
    PassiveContactObservationPlan(const configuration::AssembledVehicleSystem& assembled,
                                  std::span<const configuration::ResolvedBodyPlacement> body_placements,
                                  std::span<const std::string> representative_body_names,
                                  std::span<const std::string> world_body_names = {});

    [[nodiscard]] const scene_observation::SceneTopology& scene_topology() const { return topology_; }

    // Replay the exact binary64 times requested from the integrator. The optional
    // consumer sees the same context and forces as the tabular sample. The contact
    // of a sample is solved once, also where its detail is asked for.
    [[nodiscard]] PassiveContactSamples Replay(
        const system_assembly::SystemRuntimeContext& accepted,
        const configuration::SimulationSampleClock& sample_clock,
        std::span<const double> sample_times, const Eigen::Ref<const Eigen::MatrixXd>& dense_states,
        const std::function<void(const VehicleContactSample&,
                                 system_assembly::SystemRuntimeContext&)>& consume_sample = {},
        const SampleHeldInputs& held_inputs_at_sample = {},
        const ContactDetailRequest* detail = nullptr) const;

  private:
    const configuration::AssembledVehicleSystem& assembled_;
    scene_observation::SceneTopology topology_;
    scene_observation::BodyStateSampler world_bodies_;
    struct CarrierBinding {
        multibody_model::RigidBodyHandle body;
        multibody_model::RigidBodyHandle wheel_body;
        Eigen::Vector3d spin_axis_in_body;
    };
    std::vector<CarrierBinding> carriers_;
    std::vector<std::string> representative_names_;
    std::vector<multibody_model::RigidBodyHandle> representative_bodies_;
    std::vector<double> representative_stations_;
};

}  // namespace orvd::vehicle_simulation
