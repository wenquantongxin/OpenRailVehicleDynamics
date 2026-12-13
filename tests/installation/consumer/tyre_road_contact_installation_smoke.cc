#include <cstdio>

#include "orvd/tyre_road_contact/fe253.h"

int main() {
    using namespace orvd::tyre_road_contact;
    const Fe253Parameters parameters{
        .free_radius_meters = 0.5,
        .vertical_stiffness_newtons_per_meter = 500000.0,
        .vertical_damping_newton_seconds_per_meter = 0.0,
        .nominal_load_newtons = 18750.0,
        .nominal_friction = 1.0,
        .longitudinal_slip_stiffness_newtons = 50000.0,
        .lateral_slip_stiffness_newtons = 50000.0,
        .lateral_stiffness_load_slope = 0.0,
        .sliding_slip = 0.5,
        .sliding_force_newtons = 15000.0,
        .asymptotic_force_newtons = 10000.0,
        .inflation_pressure_kilopascals = 200.0,
        .nominal_width_meters = 0.25,
        .relaxation_length_meters = 0.5,
        .rolling_resistance_coefficient = 0.0,
        .effective_radius_coefficient = 1.0,
        .lateral_stiffness_newtons_per_meter = 0.0,
    };
    RequireValidFe253Parameters(parameters);
    const auto steady =
        CalcFe253Steady(parameters, 1.0, 1.0, parameters.nominal_load_newtons, 8.0, 0.0, 0.0);
    if (steady.longitudinal_force_newtons != 0.0 || steady.lateral_force_newtons != 0.0 ||
        steady.trail_meters != 0.0625) {
        std::fprintf(stderr, "installed FE 253 pure-rolling forces or trail differ\n");
        return 1;
    }
    return 0;
}
