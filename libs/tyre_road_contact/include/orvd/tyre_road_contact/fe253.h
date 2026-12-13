#pragma once

#include <Eigen/Core>

namespace orvd::tyre_road_contact {

struct Fe253Parameters {
    double free_radius_meters;
    double vertical_stiffness_newtons_per_meter;
    double vertical_damping_newton_seconds_per_meter;
    double nominal_load_newtons;
    double nominal_friction;
    double longitudinal_slip_stiffness_newtons;
    double lateral_slip_stiffness_newtons;
    double lateral_stiffness_load_slope;  // N per N of additional load.
    double sliding_slip;
    double sliding_force_newtons;
    double asymptotic_force_newtons;
    double inflation_pressure_kilopascals;
    double nominal_width_meters;
    double relaxation_length_meters;
    double rolling_resistance_coefficient;
    double effective_radius_coefficient;
    double lateral_stiffness_newtons_per_meter;
};

// Check once before evaluating the force law with a fixed parameter set.
void RequireValidFe253Parameters(const Fe253Parameters& parameters);

struct Fe253WheelMotion {
    Eigen::Vector3d plane_point_to_center_world_meters;
    Eigen::Vector3d center_velocity_world_meters_per_second;
    Eigen::Vector3d angular_velocity_world_radians_per_second;
    Eigen::Vector3d body_y_axis_world;  // Unit vector pointing to the wheel's right.
};

struct Fe253SteadyResult {
    // Forces on the wheel along the forward and leftward contact axes.
    double longitudinal_force_newtons;
    double lateral_force_newtons;
    double trail_meters;
    double longitudinal_slip;  // (rim speed - longitudinal speed) / longitudinal speed
    double sideslip_tangent;   // -lateral speed / longitudinal speed
};

struct Fe253ContactResult {
    Fe253SteadyResult steady;
    double camber_radians;
    double center_height_meters;
    double deflection_meters;
    double effective_radius_meters;
    double deflection_rate_meters_per_second;
    double spin_radians_per_second;  // Absolute angular velocity along the leftward spin axis.
    double longitudinal_speed_meters_per_second;
    double lateral_speed_meters_per_second;
    double travel_angle_radians;  // atan2(lateral speed, longitudinal speed).
    double normal_force_newtons;
    double lateral_force_rate_newtons_per_second;
    Eigen::Vector3d center_to_contact_world_meters;
    Eigen::Vector3d force_on_wheel_world_newtons;
    Eigen::Vector3d moment_on_wheel_at_center_world_newton_meters;
};

// The two friction coefficients are positive road properties. Speeds are signed along
// the contact axes. Requires positive normal load, nonzero longitudinal speed and slip != -1.
[[nodiscard]] Fe253SteadyResult CalcFe253Steady(
    const Fe253Parameters& parameters, double longitudinal_friction, double lateral_friction,
    double normal_force_newtons, double longitudinal_speed_meters_per_second,
    double rim_minus_longitudinal_speed_meters_per_second, double lateral_speed_meters_per_second);

// The upward unit normal and the wheel axis define the forward, leftward and upward
// contact axes. The caller owns the relaxed lateral force, positive along the leftward axis.
[[nodiscard]] Fe253ContactResult CalcFe253Contact(
    const Fe253Parameters& parameters, double longitudinal_friction, double lateral_friction,
    const Fe253WheelMotion& motion, const Eigen::Vector3d& upward_unit_normal_world,
    double lateral_force_newtons);

}  // namespace orvd::tyre_road_contact
