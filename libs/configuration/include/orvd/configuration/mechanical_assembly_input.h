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
#include "orvd/forces/independent_wheel_active_torque_plan.h"
#include "orvd/wheel_rail_contact/track_irregularity_field.h"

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
    std::vector<SeriesSpringViscousDamperForceState> series_spring_viscous_dampers;
    std::vector<PointToPointSeriesSpringBilinearDamperForceState>
        point_to_point_series_spring_bilinear_dampers;
    std::vector<TranslationalSpringDamperNominalForce> translational_spring_dampers;
    std::vector<WheelPairTargetSupportForces> wheel_pair_target_support_forces;
};

struct MechanicalContactSettings {
    VehicleWheelContactConfiguration wheel;
    VehicleContactComputationSettings computation;
    std::string rail_profile_identifier;
    double rail_profile_reference_vertical_offset_meters;
};

struct MechanicalAssemblyTrack {
    TrackGeometryRecord geometry;
    TrackCrossSection cross_section;
    std::shared_ptr<const wheel_rail_contact::TrackIrregularityField> irregularity;
};

struct MechanicalAssemblyInput {
    std::vector<MechanicalAssemblyBlock> blocks;
    // Force elements whose endpoints reach into descendant instances.
    VehicleDefinition connections;
    double gravitational_acceleration_meters_per_second_squared;
    std::optional<MechanicalAssemblyTrack> track;
    std::optional<MechanicalContactSettings> contact;
    // Held wheel torques supplied by the run recipe, in controller channel order.
    std::vector<forces::IndependentWheelActiveTorqueCoupleDefinition> active_torque_couples;
};

}  // namespace orvd::configuration
