#include "orvd/actuation/vtt_wheel_actuator.h"

#include <cstdio>
#include <initializer_list>

int main() {
    using namespace orvd::actuation;
    const VttWheelActuatorLimits limits{0.25, 0.0022, 1000.0};
    for (const double sign : {-1., 1.}) {
        const auto rising = LimitVttTorque(sign * 3000., 0., 6000., limits);
        // A falling load cuts the target immediately; the applied torque can only slew.
        const auto falling = LimitVttTorque(sign * 3000., sign * 2000., 100., limits);
        const auto unloaded = LimitVttTorque(sign * 3000., 0., -10., limits);
        if (rising.capacity_limited != sign * 1500. || rising.applied != sign * 1000. ||
            falling.capacity_limited != sign * 25. || falling.applied != sign * 1000. ||
            unloaded.applied != 0. || LimitVttSteering(sign * 0.1, 0., limits) != sign * 0.0022) {
            std::fprintf(stderr, "load cap or per-exchange slew differs for sign %g\n", sign);
            return 1;
        }
    }
    return 0;
}
