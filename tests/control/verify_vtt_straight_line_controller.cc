#include "orvd/control/vtt_straight_line_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

int main() {
    using namespace orvd::control;
    const VttStraightLineGains gains{
        .speed_proportional_gain = 40.0, .speed_integral_gain = 20.0,
        .lateral_gain_radians_per_meter = 1.5, .heading_gain = 0.5,
        .steering_limit_radians = 0.05};
    const VttStraightLineController controller(gains);
    const auto accelerating = controller.Step(6.0, 0.01, 0.02, 6.5, {});
    const auto& angles = accelerating.command.angles_radians;
    if (std::abs(angles.front() + 0.025) > 1e-14 ||
        !std::all_of(angles.begin() + 1, angles.end(), [](double a) { return a == 0.0; })) {
        std::fputs("the lead front axle must correct the rightward errors\n", stderr);
        return 1;
    }
    const auto braking = controller.Step(6.5, 1.0, 0.0, 6.0, accelerating.next_state);
    const auto opposite = controller.Step(6.5, -1.0, 0.0, 6.0, accelerating.next_state);
    if (braking.command.angles_radians.front() != -gains.steering_limit_radians ||
        opposite.command.angles_radians.front() != gains.steering_limit_radians) {
        std::fputs("both signs of steering must respect the limit\n", stderr);
        return 1;
    }
    // The speed integral after each 10 ms step is 0.005 m, then zero.
    if (!std::ranges::all_of(accelerating.command.torques_newton_metres,
                             [](double t) { return std::abs(t + 20.1) < 1e-12; }) ||
        !std::ranges::all_of(braking.command.torques_newton_metres,
                             [](double t) { return std::abs(t - 20.0) < 1e-12; })) {
        std::fputs("each wheel must apply the signed torque from the accepted PI state\n", stderr);
        return 1;
    }
    return 0;
}
