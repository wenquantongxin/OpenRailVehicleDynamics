#pragma once

#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "orvd/configuration/mechanical_initial_state.h"
#include "orvd/configuration/track_cross_section.h"
#include "orvd/configuration/track_geometry_record.h"
#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"
#include "orvd/wheel_rail_contact/wheel_rail_contact_solver.h"

namespace orvd::configuration {

// Records and endpoints carry full object addresses. Only the solver and its
// outputs use dotted names. A root object's name has no instance prefix.
[[nodiscard]] std::string SolverObjectName(std::string address);

struct MechanicalAssemblyBlock {
    std::string instance_path;
    bool uses_track_coordinates{};
    VehicleDefinition mechanics;
    std::optional<VehicleContactDeclaration> contact;
    std::vector<std::variant<WorldBodyInitialState, FreeBodyStartupState>> free_bodies;
    std::vector<RevoluteJointStartupState> revolute_joints;
    std::vector<BallRpyJointStartupState> ball_rpy_joints;
    std::vector<PrismaticJointInitialState> prismatic_joints;
    std::vector<SeriesSpringViscousDamperForceState> series_spring_viscous_dampers;
    std::vector<PointToPointSeriesSpringBilinearDamperForceState>
        point_to_point_series_spring_bilinear_dampers;
    std::vector<TranslationalSpringDamperNominalForce> translational_spring_dampers;
    std::vector<PointToPointHystereticSpringNominalForce> point_to_point_hysteretic_springs{};
    std::vector<TyreLateralForceInitialState> tyre_lateral_forces{};
    std::vector<WheelPairTargetSupportForces> wheel_pair_target_support_forces;
};

struct MechanicalContactSettings {
    VehicleWheelContactConfiguration wheel;
    VehicleContactComputationSettings computation;
    std::string rail_profile_identifier;
    // The contact theory of this calculation. Without one it is EEC and
    // FASTSIM as `computation` states them.
    std::shared_ptr<const wheel_rail_contact::WheelRailContactSolver> solver{};
};

struct MechanicalAssemblyTrack {
    TrackGeometryRecord geometry;
    TrackCrossSection cross_section;
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity;
};

struct MechanicalAssemblyInput {
    std::vector<MechanicalAssemblyBlock> blocks;
    // Force elements and constraints whose endpoints reach into descendant instances.
    VehicleDefinition connections;
    double gravitational_acceleration_meters_per_second_squared;
    std::optional<MechanicalAssemblyTrack> track;
    std::optional<MechanicalContactSettings> contact;
};

}  // namespace orvd::configuration
