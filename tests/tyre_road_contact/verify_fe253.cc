#include "orvd/tyre_road_contact/fe253.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <string_view>

#include <Eigen/Geometry>

namespace {

using Eigen::Vector3d;
using orvd::tyre_road_contact::CalcFe253Contact;
using orvd::tyre_road_contact::CalcFe253Steady;
using orvd::tyre_road_contact::Fe253Parameters;
using orvd::tyre_road_contact::Fe253WheelMotion;
using orvd::tyre_road_contact::RequireValidFe253Parameters;

void CheckClose(double actual, double expected, const char* quantity) {
    if (!(std::abs(actual - expected) <= 1e-12 * std::max(std::abs(expected), 1e-3))) {
        std::fprintf(stderr, "%s: expected %.17g, got %.17g\n", quantity, expected, actual);
        throw std::runtime_error("FE 253 scalar mismatch");
    }
}

void CheckVector(const Vector3d& actual, const Vector3d& expected, const char* quantity) {
    if (!actual.isApprox(expected, 1e-12)) {
        throw std::runtime_error(quantity);
    }
}

// 20261206_fe253_curves_linux/tdx/vtt_tire.tdx, with force-element relaxation length 0.59 m.
constexpr Fe253Parameters kTyre{
    .free_radius_meters = 0.5,
    .vertical_stiffness_newtons_per_meter = 820102.653,
    .vertical_damping_newton_seconds_per_meter = 80000.0,
    .nominal_load_newtons = 45000.0,
    .nominal_friction = 0.84,
    .longitudinal_slip_stiffness_newtons = 298257.77444735856,
    .lateral_slip_stiffness_newtons = 342000.0,
    .lateral_stiffness_load_slope = 6.156,
    .sliding_slip = 0.33060664456543626,
    .sliding_force_newtons = 31075.700024209389,
    .asymptotic_force_newtons = 14433.932167794917,
    .inflation_pressure_kilopascals = 500.0,
    .nominal_width_meters = 0.25,
    .relaxation_length_meters = 0.59,
    .rolling_resistance_coefficient = 0.0,
    .effective_radius_coefficient = 1.0,
    .lateral_stiffness_newtons_per_meter = 0.0,
};

void CheckStiffnessCap() {
    auto capped = kTyre;
    capped.nominal_load_newtons = 30000.0;
    capped.longitudinal_slip_stiffness_newtons = 387735.10678156617;
    capped.lateral_slip_stiffness_newtons = 376200.00000000006;
    capped.sliding_force_newtons = 18900.0;
    capped.asymptotic_force_newtons = 9450.0;
    RequireValidFe253Parameters(capped);

    // Both stiffnesses exceed 3 F0 / sliding_slip. At half sliding slip the
    // cubic gives 7/8 of F0 and the friction factor (P = 1, R = 1/2) is 5/6.
    const double sx = 0.3 * capped.sliding_slip;
    const double sy = 0.4 * capped.sliding_slip;
    const auto mixed = CalcFe253Steady(capped, 0.84, 0.84, 30000, 1, sx / (1 - sx), -sy / (1 - sx));
    const double force = 25200.0 * (7.0 / 8) * (5.0 / 6);
    CheckClose(mixed.longitudinal_force_newtons, 0.6 * force, "capped longitudinal stiffness");
    CheckClose(mixed.lateral_force_newtons, 0.8 * force, "capped lateral stiffness");
    const auto tail = CalcFe253Steady(capped, 0.84, 0.84, 30000, 1, 0, -2 * capped.sliding_slip);
    CheckClose(tail.lateral_force_newtons, 25200.0 * 2 / 3, "capped sliding force");
}

void CheckCurveBranches() {
    // 20261206_fe253_probes/tdx/fsl_equal_finf.tdx
    auto flat_tail = kTyre;
    flat_tail.lateral_slip_stiffness_newtons = 343005.8102705646;
    flat_tail.sliding_force_newtons = 31075.70002420939;
    flat_tail.asymptotic_force_newtons = flat_tail.sliding_force_newtons;
    RequireValidFe253Parameters(flat_tail);

    // Independent fe253_steady.py values: forces(kappa, atan(sideslip_tangent), load,
    // tyre, mu_x, mu_y) times sign(speed), with aligning_moment(..., lateral_force).
    struct CurvePoint {
        const Fe253Parameters& tyre;
        double load, speed, kappa, sideslip_tangent, mu_x, mu_y;
        double longitudinal_force, lateral_force, trail_times_force;
    };
    const CurvePoint points[] = {
        {flat_tail, 45000, 1, 0, kTyre.sliding_slip, 0.84, 0.84, 0, 37800, 0},
        {kTyre, 45000, 1, 0.03, 0.045, 0.4, 0.9,
         5977.3127037611894, 12369.899010096935, 555.27035329906892},
        {kTyre, 45000, 1, -1.5, 0.045, 1, 1,
         -26483.40206795901, -777.5238056672664, -23.897947960493159},
        {kTyre, 45000, -1, 0.03, 0.045, 0.4, 0.9,
         -5977.3127037611894, -12369.899010096935, -555.27035329906892},
    };
    for (const CurvePoint& point : points) {
        const auto result = CalcFe253Steady(point.tyre, point.mu_x, point.mu_y, point.load,
                                            point.speed, point.kappa * point.speed,
                                            -point.sideslip_tangent * point.speed);
        CheckClose(result.longitudinal_force_newtons, point.longitudinal_force, "branch Fx");
        CheckClose(result.lateral_force_newtons, point.lateral_force, "branch Fy");
        CheckClose(result.trail_meters * result.lateral_force_newtons, point.trail_times_force,
                   "branch trail times Fy");
    }

    // Derived from vtt_tire.tdx: at nominal load and friction, pure lateral slip 1
    // is on the constant base-force plateau. Fix R at 1/2 and vary f exactly.
    const double plateau = kTyre.nominal_load_newtons * kTyre.nominal_friction;
    for (double sliding_fraction : {0.5, 1.0}) {
        auto special = kTyre;
        special.sliding_force_newtons = sliding_fraction * plateau;
        special.asymptotic_force_newtons = 0.5 * special.sliding_force_newtons;
        RequireValidFe253Parameters(special);
        const auto tail = CalcFe253Steady(special, 0.84, 0.84, 45000, 1, 0, -1);
        // f = R gives P = 0 and m = |R|; f = 1 gives m = 1 before P is formed.
        CheckClose(tail.lateral_force_newtons, sliding_fraction * plateau, "friction factor");
    }

    // A rising friction factor (1 < f < R) is also free of poles.
    auto rising = kTyre;
    rising.sliding_force_newtons = 1.5 * plateau;
    rising.asymptotic_force_newtons = 2 * rising.sliding_force_newtons;
    RequireValidFe253Parameters(rising);
    const auto tail = CalcFe253Steady(rising, 0.84, 0.84, 45000, 1, 0, -2 * rising.sliding_slip);
    CheckClose(tail.lateral_force_newtons, plateau * 5 / 3, "rising friction factor");

    const auto left = CalcFe253Steady(kTyre, 0.4, 0.9, 45000, 8, 0.24, -0.36);
    const auto right = CalcFe253Steady(kTyre, 0.4, 0.9, 45000, 8, 0.24, 0.36);
    CheckClose(right.lateral_force_newtons, -left.lateral_force_newtons, "lateral reflection");
    CheckClose(right.longitudinal_force_newtons, left.longitudinal_force_newtons, "reflected Fx");
    CheckClose(right.trail_meters, left.trail_meters, "reflected trail");
}

void CheckRollingResistance() {
    auto tyre = kTyre;
    tyre.rolling_resistance_coefficient = 0.015;
    const double radius = 0.4375;
    const double load =
        tyre.vertical_stiffness_newtons_per_meter * (tyre.free_radius_meters - radius);
    for (double speed : {-7.0, 7.0}) {
        for (double spin_direction : {1.0, -1.0}) {
            const Fe253WheelMotion motion{
                {0, 0, -radius}, {speed, 0, 0}, {0, -spin_direction * speed / radius, 0},
                Vector3d::UnitY()};
            const auto result = CalcFe253Contact(tyre, 1, 1, motion, -Vector3d::UnitZ(), 0);
            if (spin_direction == 1.0) {
                CheckClose(result.steady.longitudinal_force_newtons, 0, "pure rolling Fx");
                CheckClose(result.steady.lateral_force_newtons, 0, "pure rolling Fy");
                CheckVector(result.force_on_wheel_world_newtons, -load * Vector3d::UnitZ(),
                            "pure rolling wheel force");
                const double initial_force = 100.0;
                const auto release =
                    CalcFe253Contact(tyre, 1, 1, motion, -Vector3d::UnitZ(), initial_force);
                CheckClose(release.lateral_force_rate_newtons_per_second,
                           -std::abs(speed) * initial_force / tyre.relaxation_length_meters,
                           "decay rate in both travel directions");
                CheckClose(release.moment_on_wheel_at_center_world_newton_meters.z(),
                           std::copysign(release.steady.trail_meters * initial_force, speed),
                           "trail moment changes side when reversing");
            }
            // For a straight wheel the x-force at the contact adds radius*Fx about world +Y.
            const double rolling_torque_world_y =
                std::copysign(tyre.rolling_resistance_coefficient * radius * load, speed);
            CheckClose(result.moment_on_wheel_at_center_world_newton_meters.y(),
                       radius * result.steady.longitudinal_force_newtons + rolling_torque_world_y,
                       "rolling torque follows travel, including wheel reversal");
        }
    }
}

void CheckContactGeometryAndRelaxation() {
    auto tyre = kTyre;
    tyre.effective_radius_coefficient = 1.5;
    tyre.lateral_stiffness_newtons_per_meter = 300000;
    tyre.rolling_resistance_coefficient = 0.015;
    const double camber = 0.08;
    const Vector3d right_axis(0, std::cos(camber), std::sin(camber));
    const Vector3d normal = -Vector3d::UnitZ();
    const Vector3d center(1, 2, -0.4375), plane_point(0.5, 2, 0);
    const Fe253WheelMotion motion{center - plane_point, {8, 0.32, 0.015625},
                                  -20 * right_axis + 0.2 * Vector3d::UnitX(), right_axis};
    const double current_lateral = -1000;
    const auto contact = CalcFe253Contact(tyre, 0.6, 0.9, motion, normal, current_lateral);
    const double load = tyre.vertical_stiffness_newtons_per_meter * 0.0625 +
                        tyre.vertical_damping_newton_seconds_per_meter * 0.015625;
    const double radius = 0.40625;  // r0 - 1.5*(r0 - height)
    const auto steady = CalcFe253Steady(tyre, 0.6, 0.9, load, 8, 20 * radius - 8, -0.32);
    CheckClose(contact.camber_radians, camber, "camber");
    CheckClose(contact.center_height_meters, 0.4375, "height");
    CheckClose(contact.deflection_meters, 0.0625, "deflection");
    CheckClose(contact.deflection_rate_meters_per_second, 0.015625, "deflection rate");
    CheckClose(contact.effective_radius_meters, radius, "effective radius beyond unit coefficient");
    CheckClose(contact.normal_force_newtons, load, "elastic and damping load");
    CheckClose(contact.spin_radians_per_second, 20, "absolute angular velocity along spin axis");
    CheckClose(contact.longitudinal_speed_meters_per_second, 8, "center longitudinal speed");
    CheckClose(contact.lateral_speed_meters_per_second, -0.32, "center lateral speed");
    CheckClose(contact.travel_angle_radians, std::atan2(-0.32, 8.0), "travel angle");
    CheckClose(contact.steady.longitudinal_slip, (20 * radius - 8) / 8, "longitudinal slip");
    CheckClose(contact.steady.sideslip_tangent, 0.04, "sideslip tangent");

    // e_y is world -Y. Carcass displacement uses the target, while the force and
    // the pure trail moment use the current state. The roll moment also sees this lever.
    const double offset = radius * std::tan(camber) +
                          steady.lateral_force_newtons / tyre.lateral_stiffness_newtons_per_meter;
    const Vector3d arm(0, -offset, radius);
    const Vector3d force(steady.longitudinal_force_newtons, -current_lateral, -load);
    const Vector3d torque = arm.cross(force) + Vector3d(
        0, tyre.rolling_resistance_coefficient * radius * load,
        steady.trail_meters * current_lateral);
    CheckVector(contact.center_to_contact_world_meters, arm, "contact offset");
    CheckVector(contact.force_on_wheel_world_newtons, force, "wheel-side force");
    CheckVector(contact.moment_on_wheel_at_center_world_newton_meters, torque,
                "wheel-center moment");

    const double rate = 8 / tyre.relaxation_length_meters;
    for (double time : {0.0, 0.02, 0.1}) {
        const double transient =
            (current_lateral - steady.lateral_force_newtons) * std::exp(-rate * time);
        const auto sample = CalcFe253Contact(tyre, 0.6, 0.9, motion, normal,
                                             steady.lateral_force_newtons + transient);
        CheckClose(sample.lateral_force_rate_newtons_per_second, -rate * transient,
                   "exponential relaxation derivative");
    }

    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(0.73, Vector3d(1, -2, 3).normalized()).toRotationMatrix();
    const Vector3d translation(4, -3, 5);
    const Vector3d shifted_center = rotation * center + translation;
    const Vector3d shifted_plane = rotation * plane_point + translation;
    const Fe253WheelMotion rotated{shifted_center - shifted_plane,
                                   rotation * motion.center_velocity_world_meters_per_second,
                                   rotation * motion.angular_velocity_world_radians_per_second,
                                   rotation * right_axis};
    const auto moved =
        CalcFe253Contact(tyre, 0.6, 0.9, rotated, rotation * normal, current_lateral);
    CheckClose(moved.camber_radians, contact.camber_radians, "transformed camber");
    CheckClose(moved.normal_force_newtons, load, "transformed normal force");
    CheckClose(moved.steady.longitudinal_slip, contact.steady.longitudinal_slip,
               "transformed slip");
    CheckClose(moved.steady.sideslip_tangent, contact.steady.sideslip_tangent,
               "transformed sideslip");
    CheckClose(moved.lateral_force_rate_newtons_per_second,
               contact.lateral_force_rate_newtons_per_second, "transformed lateral force rate");
    CheckVector(moved.center_to_contact_world_meters, rotation * arm, "transformed contact offset");
    CheckVector(moved.force_on_wheel_world_newtons, rotation * force, "transformed force");
    CheckVector(moved.moment_on_wheel_at_center_world_newton_meters, rotation * torque,
                "transformed moment");
}

void ExpectDomainError(std::string_view reason, auto evaluate) {
    try {
        evaluate();
    } catch (const std::invalid_argument& error) {
        if (std::string_view(error.what()).find(reason) != std::string_view::npos) {
            return;
        }
        throw;
    }
    throw std::runtime_error("expected FE 253 domain rejection");
}

void CheckParameterDomain() {
    const auto reject_zero = [](double Fe253Parameters::*member, std::string_view name) {
        auto tyre = kTyre;
        tyre.*member = 0.0;
        ExpectDomainError(name, [&] { RequireValidFe253Parameters(tyre); });
    };
    reject_zero(&Fe253Parameters::nominal_load_newtons, "nominal_load_newtons");
    reject_zero(&Fe253Parameters::nominal_friction, "nominal_friction");
    reject_zero(&Fe253Parameters::lateral_slip_stiffness_newtons, "lateral_slip_stiffness_newtons");
    reject_zero(&Fe253Parameters::sliding_slip, "sliding_slip");
    reject_zero(&Fe253Parameters::sliding_force_newtons, "sliding_force_newtons");
    reject_zero(&Fe253Parameters::inflation_pressure_kilopascals, "inflation_pressure_kilopascals");
    reject_zero(&Fe253Parameters::nominal_width_meters, "nominal_width_meters");
    reject_zero(&Fe253Parameters::relaxation_length_meters, "relaxation_length_meters");

    auto tyre = kTyre;
    tyre.longitudinal_slip_stiffness_newtons = 0.0;
    RequireValidFe253Parameters(tyre);  // Only the lateral stiffness divides the slip scaling.
    tyre.nominal_load_newtons = 30000.0;
    tyre.sliding_force_newtons = 18900.0;
    tyre.asymptotic_force_newtons = 23625.0;
    ExpectDomainError("got -2", [&] { RequireValidFe253Parameters(tyre); });
}

}  // namespace

int main() {
    try {
        CheckParameterDomain();
        CheckStiffnessCap();
        CheckCurveBranches();
        CheckRollingResistance();
        CheckContactGeometryAndRelaxation();
        ExpectDomainError("normal force", [] { (void)CalcFe253Steady(kTyre, 1, 1, -1, 8, 0, 0); });
        ExpectDomainError("longitudinal speed", [] { (void)CalcFe253Steady(kTyre, 1, 1, 45000, 0, 0, 0); });
        ExpectDomainError("longitudinal slip", [] { (void)CalcFe253Steady(kTyre, 1, 1, 45000, 8, -8, 0); });
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
