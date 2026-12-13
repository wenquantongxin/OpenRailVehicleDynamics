#include "orvd/tyre_road_contact/fe253.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>

#include <Eigen/Geometry>

namespace orvd::tyre_road_contact {
namespace {

struct FrictionRatios {
    FrictionRatios(const Fe253Parameters& parameters, double nominal_friction_force)
        : sliding(parameters.sliding_force_newtons / nominal_friction_force),
          tail(parameters.asymptotic_force_newtons / parameters.sliding_force_newtons) {}

    bool IsUnity() const { return sliding == 1.0 || tail == 1.0; }
    double PoleParameter() const { return (sliding - tail) / (1.0 - sliding); }

    double sliding;
    double tail;
};

double ReferenceForce(double slip, const Fe253Parameters& parameters,
                      double nominal_friction_force, double capped_lateral_stiffness) {
    const double y = std::abs(slip) / parameters.sliding_slip;
    double base = nominal_friction_force;
    if (y <= 1.0) {
        const double a1 =
            capped_lateral_stiffness * parameters.sliding_slip / nominal_friction_force;
        const double a3 = a1 - 2.0;
        const double a2 = 1.0 - a1 - a3;
        base *= a1 * y + a2 * y * y + a3 * (y * y * y);
    }
    base *= std::copysign(1.0, slip);

    const FrictionRatios ratios(parameters, nominal_friction_force);
    if (ratios.IsUnity()) {
        return base;
    }
    const double pole_parameter = ratios.PoleParameter();
    if (pole_parameter == 0.0) {
        return base * std::abs(ratios.tail);
    }
    return base * (pole_parameter + ratios.tail * y) / (pole_parameter + y);
}

double PneumaticTrail(const Fe253Parameters& parameters, double normal_force,
                      double theoretical_lateral_slip) {
    const double x = std::abs(theoretical_lateral_slip) / parameters.sliding_slip;
    if (x >= 1.0) {
        return 0.0;
    }
    const double half_length = normal_force / (2.0 * parameters.inflation_pressure_kilopascals *
                                               1000.0 * parameters.nominal_width_meters);
    const double remaining = 1.0 - x;
    return half_length / 3.0 * (remaining * remaining * remaining) /
           (remaining + x * x / 3.0);
}

}  // namespace

void RequireValidFe253Parameters(const Fe253Parameters& parameters) {
    const auto positive = [](const char* name, double value) {
        if (!std::isfinite(value) || value <= 0.0)
            throw std::invalid_argument(std::format("{} must be finite and positive, got {}", name, value));
    };
    const double nominal_force = parameters.nominal_friction * parameters.nominal_load_newtons;
    positive("nominal_friction * nominal_load_newtons", nominal_force);
    positive("lateral_slip_stiffness_newtons", parameters.lateral_slip_stiffness_newtons);
    positive("sliding_slip", parameters.sliding_slip);
    positive("sliding_force_newtons", parameters.sliding_force_newtons);
    positive("inflation_pressure_kilopascals", parameters.inflation_pressure_kilopascals);
    positive("nominal_width_meters", parameters.nominal_width_meters);
    positive("relaxation_length_meters", parameters.relaxation_length_meters);

    const FrictionRatios ratios(parameters, nominal_force);
    if (ratios.IsUnity()) return;
    const double pole_parameter = ratios.PoleParameter();
    if (!std::isfinite(pole_parameter) || pole_parameter < 0.0)
        throw std::invalid_argument(std::format(
            "friction factor requires finite P >= 0, got {} (sliding_force_newtons {}, "
            "asymptotic_force_newtons {}, nominal friction force {} N)",
            pole_parameter, parameters.sliding_force_newtons, parameters.asymptotic_force_newtons,
            nominal_force));
}

Fe253SteadyResult CalcFe253Steady(
    const Fe253Parameters& parameters, double longitudinal_friction, double lateral_friction,
    double normal_force_newtons, double longitudinal_speed_meters_per_second,
    double rim_minus_longitudinal_speed_meters_per_second, double lateral_speed_meters_per_second) {
    if (!(normal_force_newtons > 0.0)) {
        throw std::invalid_argument(
            std::format("normal force must be positive, got {} N", normal_force_newtons));
    }
    if (longitudinal_speed_meters_per_second == 0.0) {
        throw std::invalid_argument("longitudinal speed must be nonzero, got 0 m/s");
    }
    const double kappa = rim_minus_longitudinal_speed_meters_per_second /
                         longitudinal_speed_meters_per_second;
    if (1.0 + kappa == 0.0) {
        throw std::invalid_argument(
            "longitudinal slip must differ from -1, got -1 (dimensionless)");
    }
    const double sideslip = -lateral_speed_meters_per_second / longitudinal_speed_meters_per_second;
    const double sx = kappa / (1.0 + kappa);
    const double sy = sideslip / (1.0 + kappa);
    const double slip = std::hypot(sx, sy);
    const double trail = PneumaticTrail(parameters, normal_force_newtons, sy);
    if (slip == 0.0) {
        return {0.0, 0.0, trail, kappa, sideslip};
    }

    const double nominal_friction_force =
        parameters.nominal_friction * parameters.nominal_load_newtons;
    const double cap = 3.0 * nominal_friction_force / parameters.sliding_slip;
    const double cy0 = std::min(parameters.lateral_slip_stiffness_newtons, cap);
    const double cx0 = std::min(parameters.longitudinal_slip_stiffness_newtons, cap);
    const double cy = cy0 + parameters.lateral_stiffness_load_slope *
                                (normal_force_newtons - parameters.nominal_load_newtons);
    const double scaled_reference_force =
        cy / cy0 * parameters.nominal_friction * parameters.nominal_load_newtons;
    const double longitudinal_limit = longitudinal_friction * normal_force_newtons;
    const double lateral_limit = lateral_friction * normal_force_newtons;
    const double longitudinal_reference = ReferenceForce(
        cx0 / cy0 * (scaled_reference_force / longitudinal_limit * slip), parameters,
        nominal_friction_force, cy0);
    const double lateral_reference = ReferenceForce(
        scaled_reference_force / lateral_limit * slip, parameters, nominal_friction_force, cy0);
    const double direction = std::copysign(1.0, longitudinal_speed_meters_per_second);
    return {direction * std::copysign(std::abs(sx) / slip, kappa) *
                (longitudinal_limit / nominal_friction_force) * std::abs(longitudinal_reference),
            direction * (sy / slip) * (lateral_limit / nominal_friction_force) * lateral_reference,
            trail, kappa, sideslip};
}

Fe253ContactResult CalcFe253Contact(
    const Fe253Parameters& parameters, double longitudinal_friction, double lateral_friction,
    const Fe253WheelMotion& motion, const Eigen::Vector3d& upward_unit_normal_world,
    double lateral_force_newtons) {
    const Eigen::Vector3d spin_axis = -motion.body_y_axis_world;
    const Eigen::Vector3d heading = spin_axis.cross(upward_unit_normal_world).normalized();
    const Eigen::Vector3d lateral = upward_unit_normal_world.cross(heading);
    const double camber = std::asin(spin_axis.dot(upward_unit_normal_world));
    const double height = motion.plane_point_to_center_world_meters.dot(upward_unit_normal_world);
    const double deflection = parameters.free_radius_meters - height;
    const double radius =
        parameters.free_radius_meters - parameters.effective_radius_coefficient * deflection;
    const double deflection_rate =
        -motion.center_velocity_world_meters_per_second.dot(upward_unit_normal_world);
    const double normal_force =
        parameters.vertical_stiffness_newtons_per_meter * deflection +
        parameters.vertical_damping_newton_seconds_per_meter * deflection_rate;
    const double spin = motion.angular_velocity_world_radians_per_second.dot(spin_axis);
    const double vx = motion.center_velocity_world_meters_per_second.dot(heading);
    const double vy = motion.center_velocity_world_meters_per_second.dot(lateral);
    const Fe253SteadyResult steady = CalcFe253Steady(
        parameters, longitudinal_friction, lateral_friction, normal_force, vx,
        spin * radius - vx, vy);
    const double lateral_force_rate = std::abs(vx) / parameters.relaxation_length_meters *
                                      (steady.lateral_force_newtons - lateral_force_newtons);
    const double carcass_deflection = parameters.lateral_stiffness_newtons_per_meter == 0.0
                                         ? 0.0
                                         : steady.lateral_force_newtons /
                                               parameters.lateral_stiffness_newtons_per_meter;
    const double lateral_offset = radius * std::tan(camber) + carcass_deflection;
    const Eigen::Vector3d arm = lateral_offset * lateral - radius * upward_unit_normal_world;
    const Eigen::Vector3d force = steady.longitudinal_force_newtons * heading +
                                  lateral_force_newtons * lateral +
                                  normal_force * upward_unit_normal_world;
    const double direction = std::copysign(1.0, vx);
    const double trail_moment = -direction * steady.trail_meters * lateral_force_newtons;
    const double rolling_moment =
        -parameters.rolling_resistance_coefficient * radius * normal_force * direction;
    const Eigen::Vector3d moment =
        arm.cross(force) + trail_moment * upward_unit_normal_world + rolling_moment * lateral;
    return {.steady = steady,
            .camber_radians = camber,
            .center_height_meters = height,
            .deflection_meters = deflection,
            .effective_radius_meters = radius,
            .deflection_rate_meters_per_second = deflection_rate,
            .spin_radians_per_second = spin,
            .longitudinal_speed_meters_per_second = vx,
            .lateral_speed_meters_per_second = vy,
            .travel_angle_radians = std::atan2(vy, vx),
            .normal_force_newtons = normal_force,
            .lateral_force_rate_newtons_per_second = lateral_force_rate,
            .center_to_contact_world_meters = arm,
            .force_on_wheel_world_newtons = force,
            .moment_on_wheel_at_center_world_newton_meters = moment};
}

}  // namespace orvd::tyre_road_contact
