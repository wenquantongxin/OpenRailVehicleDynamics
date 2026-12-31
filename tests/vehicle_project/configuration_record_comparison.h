#pragma once

#include <algorithm>
#include <cstddef>
#include <tuple>
#include <utility>
#include <vector>

#include "orvd/configuration/vehicle_contact_record.h"
#include "orvd/configuration/vehicle_definition.h"

// Member-by-member comparison of the configuration records a vehicle project
// holds and generates: the vehicle definition and the wheel-rail contact
// record, with every record they contain.

namespace orvd::configuration_record_comparison {

// The members of each record type the comparison descends into, in
// declaration order. A structured binding has to name every member of its
// type, so a member added to one of these records stops every test using this
// comparison compiling until the comparison covers it.

inline auto Members(const configuration::VehicleRigidBodyDefinition& body) {
    const auto& [name, moves_freely_in_world, mass, center_of_mass, inertia_moments,
                 inertia_products] = body;
    return std::tie(name, moves_freely_in_world, mass, center_of_mass, inertia_moments,
                    inertia_products);
}

inline auto Members(const configuration::VehicleFixedFrameDefinition& frame) {
    const auto& [name, body_name, position, rotation] = frame;
    return std::tie(name, body_name, position, rotation);
}

inline auto Members(const configuration::VehicleAngleDrivenFrameDefinition& frame) {
    const auto& [name, parent, position, rotation, axis, channel] = frame;
    return std::tie(name, parent, position, rotation, axis, channel);
}

inline auto Members(const configuration::VehicleRevoluteJointDefinition& joint) {
    const auto& [name, parent_frame_name, child_frame_name, axis, damping] = joint;
    return std::tie(name, parent_frame_name, child_frame_name, axis, damping);
}

inline auto Members(const configuration::VehicleBallRpyJointDefinition& joint) {
    const auto& [name, parent_frame_name, child_frame_name, default_angles] = joint;
    return std::tie(name, parent_frame_name, child_frame_name, default_angles);
}

inline auto Members(const configuration::VehiclePrismaticJointDefinition& joint) {
    const auto& [name, parent_frame_name, child_frame_name, axis, damping] = joint;
    return std::tie(name, parent_frame_name, child_frame_name, axis, damping);
}

inline auto Members(const forces::ActiveTorqueCoupleDefinition& couple) {
    const auto& [channel, axis_provider, driven, reaction] = couple;
    return std::tie(channel, axis_provider, driven, reaction);
}

inline auto Members(const tyre_road_contact::Fe253Parameters& parameters) {
    const auto& [free_radius, vertical_stiffness, vertical_damping, nominal_load,
                 nominal_friction, longitudinal_slip_stiffness, lateral_slip_stiffness,
                 lateral_stiffness_load_slope, sliding_slip, sliding_force, asymptotic_force,
                 inflation_pressure, nominal_width, relaxation_length, rolling_resistance,
                 effective_radius_coefficient, lateral_stiffness] = parameters;
    return std::tie(free_radius, vertical_stiffness, vertical_damping, nominal_load,
                    nominal_friction, longitudinal_slip_stiffness, lateral_slip_stiffness,
                    lateral_stiffness_load_slope, sliding_slip, sliding_force, asymptotic_force,
                    inflation_pressure, nominal_width, relaxation_length, rolling_resistance,
                    effective_radius_coefficient, lateral_stiffness);
}

inline auto Members(const forces::TyreRoadContactDefinition& tyre) {
    const auto& [name, wheel_body_name, parameters, longitudinal_friction, lateral_friction] = tyre;
    return std::tie(name, wheel_body_name, parameters, longitudinal_friction, lateral_friction);
}

inline auto Members(const configuration::VehicleWeldJointDefinition& joint) {
    const auto& [name, parent_frame_name, child_frame_name] = joint;
    return std::tie(name, parent_frame_name, child_frame_name);
}

template <class Parameters>
inline auto Members(const configuration::ForceElementDefinition<Parameters>& element) {
    const auto& [name, reference_frame_name, opposite_frame_name, parameters,
                 force_element_order] = element;
    return std::tie(name, reference_frame_name, opposite_frame_name, parameters,
                    force_element_order);
}

template <class Parameters>
inline auto Members(const configuration::SingleAxisForceElementDefinition<Parameters>& element) {
    const auto& [name, reference_frame_name, opposite_frame_name, axis, parameters,
                 force_element_order] = element;
    return std::tie(name, reference_frame_name, opposite_frame_name, axis, parameters,
                    force_element_order);
}

template <class Parameters>
inline auto Members(const configuration::RevoluteForceElementDefinition<Parameters>& element) {
    const auto& [name, joint_name, parameters, force_element_order] = element;
    return std::tie(name, joint_name, parameters, force_element_order);
}

inline auto Members(const forces::TranslationalSpringDamperParameters& parameters) {
    const auto& [stiffness, damping] = parameters;
    return std::tie(stiffness, damping);
}

inline auto Members(const forces::RollSpringDamperCoupleParameters& parameters) {
    const auto& [stiffness, damping] = parameters;
    return std::tie(stiffness, damping);
}

inline auto Members(const forces::SeriesSpringViscousDamperParameters& parameters) {
    const auto& [stiffness, damping] = parameters;
    return std::tie(stiffness, damping);
}

inline auto Members(const forces::PointToPointSeriesSpringBilinearDamperParameters& parameters) {
    const auto& [stiffness, damping_below_knee, knee_force, damping_above_knee] = parameters;
    return std::tie(stiffness, damping_below_knee, knee_force, damping_above_knee);
}

inline auto Members(const forces::PointToPointLinearSpringDamperParameters& parameters) {
    const auto& [nominal_length, stiffness, damping] = parameters;
    return std::tie(nominal_length, stiffness, damping);
}

inline auto Members(const forces::PointToPointHystereticSpringParameters& parameters) {
    const auto& [nominal_length, stiffness, hysteresis_ratio, hysteresis_transition_speed] =
        parameters;
    return std::tie(nominal_length, stiffness, hysteresis_ratio, hysteresis_transition_speed);
}

inline auto Members(const forces::SaturatedPiecewiseLinearDamperPoint& point) {
    const auto& [relative_velocity, force] = point;
    return std::tie(relative_velocity, force);
}

inline auto Members(const forces::SaturatedPiecewiseLinearDamperParameters& parameters) {
    const auto& [curve] = parameters;
    return std::tie(curve);
}

inline auto Members(const forces::ReferenceFrameLinearBushingParameters& parameters) {
    const auto& [translational_stiffness, translational_damping, rotational_damping] = parameters;
    return std::tie(translational_stiffness, translational_damping, rotational_damping);
}

inline auto Members(const forces::PointPlaneContactParameters& parameters) {
    const auto& [stiffness, damping, depth, friction, speed] = parameters;
    return std::tie(stiffness, damping, depth, friction, speed);
}

inline auto Members(const forces::RevoluteSpringDamperParameters& parameters) {
    const auto& [stiffness, damping, angle, torque] = parameters;
    return std::tie(stiffness, damping, angle, torque);
}

inline auto Members(const forces::PrescribedForceParameters& parameters) {
    const auto& [direction, force] = parameters;
    return std::tie(direction, force);
}

inline auto Members(const configuration::VehicleFramePairConstraintDefinition& constraint) {
    const auto& [name, first_frame_name, second_frame_name, origins_held_along, held_rotation,
                 constraint_order, may_be_redundant] = constraint;
    return std::tie(name, first_frame_name, second_frame_name, origins_held_along, held_rotation,
                    constraint_order, may_be_redundant);
}

inline auto Members(const configuration::VehicleDistanceConstraintDefinition& constraint) {
    const auto& [name, first_frame_name, second_frame_name, distance_meters, constraint_order,
                 may_be_redundant] = constraint;
    return std::tie(name, first_frame_name, second_frame_name, distance_meters, constraint_order,
                    may_be_redundant);
}

inline auto Members(const configuration::VehicleCoordinateCouplingTermDefinition& term) {
    const auto& [joint_name, coefficient] = term;
    return std::tie(joint_name, coefficient);
}

inline auto Members(const configuration::VehicleCoordinateCouplingDefinition& coupling) {
    const auto& [name, terms, constant, constraint_order, may_be_redundant] = coupling;
    return std::tie(name, terms, constant, constraint_order, may_be_redundant);
}

inline auto Members(const configuration::VehicleMechanicalTrackStationLayoutDefinition& layout) {
    const auto& [wheel_pair_station_reference_body_names] = layout;
    return std::tie(wheel_pair_station_reference_body_names);
}

inline auto Members(const configuration::VehicleForceElementDefinitions& elements) {
    const auto& [translational_spring_dampers, roll_spring_damper_couples,
                 series_spring_viscous_dampers, point_to_point_series_spring_bilinear_dampers,
                 point_to_point_linear_spring_dampers, point_to_point_hysteretic_springs,
                 saturated_piecewise_linear_dampers, reference_frame_linear_bushings,
                 point_plane_contacts, revolute_spring_dampers, prescribed_forces] = elements;
    return std::tie(translational_spring_dampers, roll_spring_damper_couples,
                    series_spring_viscous_dampers, point_to_point_series_spring_bilinear_dampers,
                    point_to_point_linear_spring_dampers, point_to_point_hysteretic_springs,
                    saturated_piecewise_linear_dampers, reference_frame_linear_bushings,
                    point_plane_contacts, revolute_spring_dampers, prescribed_forces);
}

inline auto Members(const configuration::VehicleDefinition& vehicle) {
    const auto& [vehicle_name, mechanical_definition_identifier, mechanical_track_station_layout,
                 rigid_bodies, fixed_frames, angle_driven_frames, revolute_joints, ball_rpy_joints,
                 prismatic_joints, weld_joints, force_elements,
                 active_torque_couples, tyre_road_contacts, frame_pair_constraints,
                 distance_constraints, coordinate_couplings] = vehicle;
    return std::tie(vehicle_name, mechanical_definition_identifier, mechanical_track_station_layout,
                    rigid_bodies, fixed_frames, angle_driven_frames, revolute_joints, ball_rpy_joints,
                    prismatic_joints, weld_joints, force_elements,
                    active_torque_couples, tyre_road_contacts, frame_pair_constraints,
                    distance_constraints, coordinate_couplings);
}

inline auto Members(const configuration::VehicleContactCarrierDeclaration& carrier) {
    const auto& [carrier_name, body_name, rotation_body_from_profile] = carrier;
    return std::tie(carrier_name, body_name, rotation_body_from_profile);
}

inline auto Members(const configuration::VehicleContactInterfaceDeclaration& interface) {
    const auto& [interface_name, carrier_name, wheel_body_name, side, revolute_joint_name] =
        interface;
    return std::tie(interface_name, carrier_name, wheel_body_name, side, revolute_joint_name);
}

inline auto Members(const configuration::VehicleContactDeclaration& declaration) {
    const auto& [carriers, interfaces] = declaration;
    return std::tie(carriers, interfaces);
}

inline auto Members(const configuration::VehicleWheelContactConfiguration& wheel) {
    const auto& [profile, nominal_rolling_radius, lateral_datum_magnitude] = wheel;
    return std::tie(profile, nominal_rolling_radius, lateral_datum_magnitude);
}

inline auto Members(const configuration::VehicleContactGeometrySettings& geometry) {
    const auto& [envelope_bin_width, rail_profile_rescan_step] = geometry;
    return std::tie(envelope_bin_width, rail_profile_rescan_step);
}

inline auto Members(const configuration::VehicleNormalContactSettings& normal) {
    const auto& [penetration_equivalence_factor, reference_damping, reference_stiffness,
                 damping_activation_penetration] = normal;
    return std::tie(penetration_equivalence_factor, reference_damping, reference_stiffness,
                    damping_activation_penetration);
}

inline auto Members(const configuration::VehicleTangentialContactSettings& tangential) {
    const auto& [longitudinal_cells, lateral_strips, refinement_width] = tangential;
    return std::tie(longitudinal_cells, lateral_strips, refinement_width);
}

inline auto Members(const wheel_rail_contact::ContactMaterial& material) {
    const auto& [youngs_modulus, poisson_ratio] = material;
    return std::tie(youngs_modulus, poisson_ratio);
}

inline auto Members(const wheel_rail_contact::CreepageConfiguration& creepage) {
    const auto& [minimum_reference_speed] = creepage;
    return std::tie(minimum_reference_speed);
}

inline auto Members(const wheel_rail_contact::FrictionLaw& friction) {
    const auto& [static_coefficient, limiting_fraction, decay, minimum_reference_speed] = friction;
    return std::tie(static_coefficient, limiting_fraction, decay, minimum_reference_speed);
}

inline auto Members(
    const wheel_rail_contact::WheelProfilePreprocessingConfiguration& preprocessing) {
    const auto& [equal_arc_length_rescan_step] = preprocessing;
    return std::tie(equal_arc_length_rescan_step);
}

inline auto Members(const configuration::VehicleContactComputationSettings& computation) {
    const auto& [contact_strategy_identifier, profile_origin_mode, material, geometry, normal,
                 creepage, friction, tangential, creep_coefficients_outside_table,
                 wheel_profile_preprocessing] = computation;
    return std::tie(contact_strategy_identifier, profile_origin_mode, material, geometry, normal,
                    creepage, friction, tangential, creep_coefficients_outside_table,
                    wheel_profile_preprocessing);
}

inline auto Members(const configuration::VehicleContactRecord& record) {
    const auto& [declaration, wheel, computation] = record;
    return std::tie(declaration, wheel, computation);
}

template <typename Value>
bool Same(const Value& expected, const Value& actual);

template <typename Value>
bool Same(const std::vector<Value>& expected, const std::vector<Value>& actual) {
    return std::ranges::equal(
        expected, actual, [](const Value& left, const Value& right) { return Same(left, right); });
}

template <typename Tuple, std::size_t... Index>
bool SameMembers(const Tuple& expected, const Tuple& actual, std::index_sequence<Index...>) {
    return (Same(std::get<Index>(expected), std::get<Index>(actual)) && ...);
}

// Records compare member by member; every other value by its own equality,
// exactly, because a generated record is a copy and no arithmetic separates it
// from its source.
template <typename Value>
bool Same(const Value& expected, const Value& actual) {
    if constexpr (requires { Members(expected); }) {
        const auto expected_members = Members(expected);
        return SameMembers(
            expected_members, Members(actual),
            std::make_index_sequence<std::tuple_size_v<decltype(expected_members)>>{});
    } else {
        return expected == actual;
    }
}

}  // namespace orvd::configuration_record_comparison
