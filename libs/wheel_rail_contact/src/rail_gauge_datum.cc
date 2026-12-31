#include "orvd/wheel_rail_contact/rail_gauge_datum.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "orvd/interpolation/natural_cubic_spline.h"
#include "profile_geometry_internal.h"

namespace orvd::wheel_rail_contact {
namespace {

using interpolation::NaturalCubicSpline;

// The innermost point of the right rail can lie above the measuring plane.
// Split the rolled profile where either coordinate turns. On each piece the
// limiting point is an endpoint or the unique crossing of that plane.
double GaugeFaceOffset(const NaturalCubicSpline& y, const NaturalCubicSpline& z,
                       double depth, const std::string& identifier) {
    std::vector<double> cuts{y.knot(0)};
    for (std::size_t i = 0; i + 1 < y.size(); ++i) {
        for (const auto* axis : {&y, &z}) {
            const auto& p = axis->polynomial(i);
            internal::ForEachExtremum(p.cubic, p.quadratic, p.linear, [&](double t) {
                cuts.push_back(std::lerp(y.knot(i), y.knot(i + 1), t));
            });
        }
        cuts.push_back(y.knot(i + 1));
    }
    std::ranges::sort(cuts);
    const auto vertical = [&](double t) { return z.Evaluate(t); };
    const auto [crown, bottom] = std::ranges::minmax(cuts, {}, vertical);
    const double level = vertical(crown) + depth;
    if (level > vertical(bottom)) {
        throw RailGaugeError(RailGaugeField::kMeasuringDepth,
                             "'" + identifier + "' never reaches " + std::to_string(depth) +
                                 " m below its crown, so it has no gauge face");
    }

    double face = y.Evaluate(crown);
    for (std::size_t i = 1; i < cuts.size(); ++i) {
        double a = cuts[i - 1], b = cuts[i];
        if (vertical(a) > vertical(b)) std::swap(a, b);
        if (vertical(a) > level) continue;
        face = std::min(face, y.Evaluate(a));
        if (vertical(b) > level) {
            while (true) {
                const double mid = std::midpoint(a, b);
                if (mid == a || mid == b) break;
                if (vertical(mid) > level) {
                    b = mid;
                } else {
                    a = mid;
                }
            }
        }
        face = std::min(face, y.Evaluate(b));
    }
    return -face;
}

}  // namespace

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

    // Measure the authored right rail once in its laid orientation. The
    // opposite rail is its mirror, including the parameterisation of the head.
    const auto profile = rail_profile.ResolveForSide(WheelSide::kRight);
    const auto lateral = profile.lateral_meters();
    const auto vertical = profile.vertical_meters();
    const auto chord = internal::ChordParameters(lateral, vertical);
    const double cosine = std::cos(-rail_cant_radians);
    const double sine = std::sin(-rail_cant_radians);
    std::vector<double> y(chord.size()), z(chord.size());
    for (std::size_t i = 0; i < chord.size(); ++i) {
        y[i] = cosine * lateral[i] - sine * vertical[i];
        z[i] = sine * lateral[i] + cosine * vertical[i];
    }

    const double offset = GaugeFaceOffset({chord, y}, {chord, z}, gauge_measuring_depth_meters,
                                          rail_profile.identifier());
    RailGaugeDatum datum{offset, 0.5 * track_gauge_meters + offset, -rail_cant_radians};
    if (side == WheelSide::kLeft) {
        datum.lateral_datum_meters = -datum.lateral_datum_meters;
        datum.roll_radians = -datum.roll_radians;
        std::ranges::reverse(y);
        std::ranges::reverse(z);
        for (double& v : y) v = -v;
    }
    return {datum, std::move(y), std::move(z)};
}

RailGaugeDatum ComputeRailGaugeDatum(const ProfilePoints& rail_profile, double track_gauge_meters,
                                     double gauge_measuring_depth_meters, double rail_cant_radians,
                                     WheelSide side) {
    return LayRailProfile(rail_profile, track_gauge_meters, gauge_measuring_depth_meters,
                          rail_cant_radians, side)
        .datum;
}

}  // namespace orvd::wheel_rail_contact
