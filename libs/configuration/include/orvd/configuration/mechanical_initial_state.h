#pragma once

#include <memory>
#include <vector>

#include "orvd/configuration/initial_positions.h"
#include "orvd/configuration/resolved_startup_state.h"
#include "orvd/system_assembly/system_instance.h"

namespace orvd::configuration {

class AssembledVehicleSystem;

struct WorldBodyInitialState {
    FreeBodyInitialPose world_pose;
    Eigen::Vector3d origin_velocity_in_world_meters_per_second;
    Eigen::Vector3d angular_velocity_in_body_radians_per_second;
};

// Owns the initial joint and force records and the free bodies placed in world coordinates.
struct MechanicalInitialState {
    std::vector<WorldBodyInitialState> free_bodies;
    std::vector<RevoluteJointStartupState> revolute_joints;
    std::vector<BallRpyJointStartupState> ball_rpy_joints;
    std::vector<SeriesSpringViscousDamperForceState> series_spring_viscous_dampers;
    std::vector<PointToPointSeriesSpringBilinearDamperForceState>
        point_to_point_series_spring_bilinear_dampers;
    std::vector<TranslationalSpringDamperNominalForce> translational_spring_dampers;

    [[nodiscard]] InitialPositions PositionsInWorld() const;
    [[nodiscard]] std::unique_ptr<system_assembly::SystemRuntimeContext> MakeInitialRuntimeContext(
        const AssembledVehicleSystem& system) const;
};

}  // namespace orvd::configuration
