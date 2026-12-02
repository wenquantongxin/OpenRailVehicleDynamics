#include "orvd/wheel_rail_contact/rail_gauge_datum.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace orvd::wheel_rail_contact {
LaidRailProfile LayRailProfile(const ProfilePoints& rail_profile, double track_gauge_meters,
                               double gauge_measuring_depth_meters, double rail_cant_radians,
                               WheelSide side) {
    if (rail_profile.role() != ProfileRole::kRail) {
        throw RailGaugeError(RailGaugeField::kProfile,
                             "'" + rail_profile.identifier() +
                                 "' is a wheel profile; a gauge datum is a property of a rail");
    }
    if (!std::isfinite(track_gauge_meters) || !(track_gauge_meters > 0.0)) {
        throw RailGaugeError(RailGaugeField::kGauge, "the track gauge is " +
                                                         std::to_string(track_gauge_meters) +
                                                         " m; it must be finite and positive");
    }
    if (!std::isfinite(gauge_measuring_depth_meters) ||
        !(gauge_measuring_depth_meters > 0.0)) {
        throw RailGaugeError(RailGaugeField::kMeasuringDepth,
                             "the gauge measuring depth is " +
                                 std::to_string(gauge_measuring_depth_meters) +
                                 " m; it must be finite and positive, since the gauge face lies "
                                 "below the crown");
    }
    if (!std::isfinite(rail_cant_radians)) {
        throw RailGaugeError(RailGaugeField::kCant, "the rail cant is not finite");
    }

    // The right rail leans toward the track centre: with the lateral axis
    // pointing right and the vertical axis pointing down, that is a negative
    // roll about the forward axis. The left rail is its mirror.
    const double roll = (side == WheelSide::kRight) ? -rail_cant_radians
                                                    : rail_cant_radians;

    const auto profile = rail_profile.ResolveForSide(side);
    const auto lateral = profile.lateral_meters();
    const auto vertical = profile.vertical_meters();
    const std::size_t count = lateral.size();
    const double cosine = std::cos(roll);
    const double sine = std::sin(roll);

    std::vector<double> rolled_lateral(count, 0.0);
    std::vector<double> rolled_vertical(count, 0.0);
    for (std::size_t index = 0; index < count; ++index) {
        rolled_lateral[index] = cosine * lateral[index] - sine * vertical[index];
        rolled_vertical[index] = sine * lateral[index] + cosine * vertical[index];
    }

    std::vector<std::size_t> order(count);
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::sort(order.begin(), order.end(),
              [&rolled_lateral](std::size_t left, std::size_t right) {
                  return rolled_lateral[left] < rolled_lateral[right];
              });

    // The crown is the least vertical coordinate, because the vertical axis
    // points down.
    const double measuring_level = std::ranges::min(rolled_vertical) + gauge_measuring_depth_meters;
    std::vector<double> crossings;
    for (std::size_t index = 0; index + 1 < count; ++index) {
        const std::size_t here = order[index];
        const std::size_t next = order[index + 1];
        const double below = rolled_vertical[here] - measuring_level;
        const double above = rolled_vertical[next] - measuring_level;
        if (below * above > 0.0) {
            continue;
        }
        const double left = rolled_lateral[here];
        const double right = rolled_lateral[next];
        // A segment lying exactly on the measuring level contributes its
        // midpoint; a segment crossing it contributes the crossing.
        crossings.push_back(above == below
                                ? 0.5 * (left + right)
                                : left + (0.0 - below) * (right - left) / (above - below));
    }
    if (crossings.empty()) {
        throw RailGaugeError(RailGaugeField::kMeasuringDepth,
                             "'" + rail_profile.identifier() + "' never reaches " +
                                 std::to_string(gauge_measuring_depth_meters) +
                                 " m below its crown, so it has no gauge face");
    }

    // The gauge face is the one facing the track centre.
    const double offset =
        side == WheelSide::kRight ? -std::ranges::min(crossings) : std::ranges::max(crossings);

    RailGaugeDatum datum;
    datum.gauge_face_offset_meters = offset;
    datum.lateral_datum_meters = (side == WheelSide::kRight)
                                     ? (0.5 * track_gauge_meters + offset)
                                     : -(0.5 * track_gauge_meters + offset);
    datum.roll_radians = roll;
    return {datum, std::move(rolled_lateral), std::move(rolled_vertical)};
}

RailGaugeDatum ComputeRailGaugeDatum(const ProfilePoints& rail_profile, double track_gauge_meters,
                                     double gauge_measuring_depth_meters, double rail_cant_radians,
                                     WheelSide side) {
    return LayRailProfile(rail_profile, track_gauge_meters, gauge_measuring_depth_meters,
                          rail_cant_radians, side)
        .datum;
}

}  // namespace orvd::wheel_rail_contact
