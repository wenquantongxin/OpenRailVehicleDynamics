#pragma once

#include <array>

namespace orvd::control {

inline constexpr double kVttControlPeriodSeconds = 0.01;

/// In section order: axle angles are front then rear, wheel torques FL, FR, RL, RR.
/// Signs follow the axes specified by the producer (ORVD +Z/+Y or EA up/left).
struct VttControlCommand {
    std::array<double, 6> angles_radians{};
    std::array<double, 12> torques_newton_metres{};
};

}  // namespace orvd::control
