#pragma once

#include <tuple>
#include <type_traits>

#include "orvd/vehicle_project/vehicle_project.h"

namespace orvd::vehicle_project::internal {

template <typename Record, typename Value>
struct InitialField {
    const char* key;
    Value Record::* member;
    // Left out of a record that states nothing there.
    bool optional{false};
};

inline constexpr InitialField kInitialBodyPosition{"position_meters",
                                                   &FreeBodyInitialState::position_meters};
inline constexpr InitialField kInitialBodyVelocity{
    "body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second",
    &FreeBodyInitialState::
        body_origin_velocity_in_inertial_expressed_in_reference_frame_meters_per_second};

constexpr auto InitialFields(std::type_identity<FreeBodyInitialState>) {
    using Row = FreeBodyInitialState;
    return std::tuple{
        InitialField{"body_name", &Row::body_name}, kInitialBodyPosition,
        InitialField{"rotation_reference_from_body", &Row::rotation_reference_from_body},
        kInitialBodyVelocity,
        InitialField{
            "body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second",
            &Row::body_angular_velocity_in_inertial_expressed_in_body_frame_radians_per_second}};
}

constexpr auto InitialFields(std::type_identity<configuration::RevoluteJointStartupState>) {
    using Row = configuration::RevoluteJointStartupState;
    return std::tuple{
        InitialField{"joint_name", &Row::joint_name},
        InitialField{"position_radians", &Row::position_radians},
        InitialField{"angular_rate_radians_per_second", &Row::angular_rate_radians_per_second}};
}

constexpr auto InitialFields(std::type_identity<configuration::BallRpyJointStartupState>) {
    using Row = configuration::BallRpyJointStartupState;
    return std::tuple{
        InitialField{"joint_name", &Row::joint_name},
        InitialField{"roll_pitch_yaw_angles_radians", &Row::roll_pitch_yaw_angles_radians},
        InitialField{
            "angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second",
            &Row::
                angular_velocity_of_child_in_parent_expressed_in_parent_frame_radians_per_second}};
}

constexpr auto InitialFields(std::type_identity<configuration::PrismaticJointInitialState>) {
    using Row = configuration::PrismaticJointInitialState;
    return std::tuple{
        InitialField{"joint_name", &Row::joint_name},
        InitialField{"displacement_meters", &Row::displacement_meters},
        InitialField{"linear_rate_meters_per_second", &Row::linear_rate_meters_per_second}};
}

constexpr auto InitialFields(std::type_identity<configuration::TyreLateralForceInitialState>) {
    using Row = configuration::TyreLateralForceInitialState;
    return std::tuple{InitialField{"tyre_name", &Row::tyre_name},
                      InitialField{"lateral_force_newtons", &Row::lateral_force_newtons}};
}

constexpr auto InitialFields(
    std::type_identity<configuration::TranslationalSpringDamperNominalForce>) {
    using Row = configuration::TranslationalSpringDamperNominalForce;
    return std::tuple{InitialField{"element_name", &Row::element_name},
                      InitialField{"force_on_reference_end_in_reference_frame_newtons",
                                   &Row::force_on_reference_end_in_reference_frame_newtons},
                      InitialField{"components_kept_by_preload", &Row::components_kept_by_preload, true}};
}

constexpr auto InitialFields(
    std::type_identity<configuration::PointToPointHystereticSpringNominalForce>) {
    using Row = configuration::PointToPointHystereticSpringNominalForce;
    return std::tuple{InitialField{"element_name", &Row::element_name},
                      InitialField{"axial_force_newtons", &Row::axial_force_newtons},
                      InitialField{"kept_by_preload", &Row::kept_by_preload}};
}

template <typename Row>
    requires requires { &Row::reference_end_axial_force_newtons; }
constexpr auto InitialFields(std::type_identity<Row>) {
    return std::tuple{
        InitialField{"element_name", &Row::element_name},
        InitialField{"reference_end_axial_force_newtons", &Row::reference_end_axial_force_newtons}};
}

constexpr auto InitialFields(std::type_identity<CarrierTargetSupportForces>) {
    using Row = CarrierTargetSupportForces;
    return std::tuple{
        InitialField{"carrier_name", &Row::carrier_name},
        InitialField{"left_support_force_newtons", &Row::left_support_force_newtons},
        InitialField{"right_support_force_newtons", &Row::right_support_force_newtons}};
}

}  // namespace orvd::vehicle_project::internal
