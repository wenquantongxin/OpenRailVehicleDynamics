#pragma once

#include <memory>
#include <span>
#include <string>
#include <vector>

#include "orvd/configuration/initial_positions.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::configuration {

class AssembledVehicleSystem;

struct WorldBodyInitialState {
    FreeBodyInitialPose world_pose;
    Eigen::Vector3d origin_velocity_in_world_meters_per_second{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity_in_body_radians_per_second{Eigen::Vector3d::Zero()};
};

struct PrismaticJointInitialState {
    std::string joint_name;
    double displacement_meters{};
    double linear_rate_meters_per_second{};

    bool operator==(const PrismaticJointInitialState&) const = default;
};

struct TyreLateralForceInitialState {
    std::string tyre_name;
    double lateral_force_newtons{};  // Positive along the tyre's leftward axis.

    bool operator==(const TyreLateralForceInitialState&) const = default;
};

// The preload of one point-to-point hysteretic spring: its spring force at the nominal length,
// positive in tension.
struct PointToPointHystereticSpringNominalForce {
    std::string element_name;
    double axial_force_newtons{};
    // Whether a preload calculation keeps the stated force. The mark affects nothing else.
    bool kept_by_preload{};

    bool operator==(const PointToPointHystereticSpringNominalForce&) const = default;
};

// Owns the initial joint and force records and the free bodies placed in world coordinates.
struct MechanicalInitialState {
    std::vector<WorldBodyInitialState> free_bodies;
    std::vector<RevoluteJointStartupState> revolute_joints;
    std::vector<BallRpyJointStartupState> ball_rpy_joints;
    std::vector<PrismaticJointInitialState> prismatic_joints;
    std::vector<SeriesSpringViscousDamperForceState> series_spring_viscous_dampers;
    std::vector<PointToPointSeriesSpringBilinearDamperForceState>
        point_to_point_series_spring_bilinear_dampers;
    std::vector<TranslationalSpringDamperNominalForce> translational_spring_dampers;
    std::vector<PointToPointHystereticSpringNominalForce> point_to_point_hysteretic_springs{};
    std::vector<TyreLateralForceInitialState> tyre_lateral_forces{};

    [[nodiscard]] InitialPositions PositionsInWorld() const;
    [[nodiscard]] Eigen::VectorXd GeneralizedVelocities(
        const multibody_model::MultibodyModel& model) const;
    // Explicit projection hints follow contact carrier order. Omitting them
    // keeps the assembled plan's initial projection stations.
    [[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> MakeInitialRuntimeContext(
        const AssembledVehicleSystem& system,
        std::span<const double> projection_station_hints_meters = {}) const;
    // The same positions and nominal forces at rest, without internal forces.
    // Records of those need not be there yet.
    [[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> MakeRuntimeContextAtRest(
        const AssembledVehicleSystem& system) const;
};

}  // namespace orvd::configuration
