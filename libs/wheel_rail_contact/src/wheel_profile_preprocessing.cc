#include "orvd/wheel_rail_contact/wheel_profile_preprocessing.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

#include "orvd/interpolation/natural_cubic_spline.h"
#include "profile_geometry_internal.h"

namespace orvd::wheel_rail_contact {
namespace {

using interpolation::NaturalCubicSpline;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("profile preprocessing: " + detail);
}

// Measure the parametric spline with two chords per authored point.
double EstimateLength(const NaturalCubicSpline& y, const NaturalCubicSpline& z) {
    const std::size_t segments = 2 * y.size();
    const double end = y.knot(y.size() - 1);
    double length = 0.0;
    double prev_y = y.Evaluate(0.0), prev_z = z.Evaluate(0.0);
    for (std::size_t i = 1; i <= segments; ++i) {
        const double t = end * (static_cast<double>(i) / static_cast<double>(segments));
        const double next_y = y.Evaluate(t), next_z = z.Evaluate(t);
        length += std::hypot(next_y - prev_y, next_z - prev_z);
        prev_y = next_y;
        prev_z = next_z;
    }
    return length;
}

WheelProfileControlNodes Rescan(const ProfilePoints& authored, double step) {
    auto profile = authored.ResolveForSide(WheelSide::kRight);
    const auto lateral = profile.lateral_meters();
    const auto vertical = profile.vertical_meters();
    if (step == 0.0) {
        auto slopes = NaturalCubicSpline(lateral, vertical).nodal_slopes();
        return {std::move(profile).lateral_meters(), std::move(profile).vertical_meters(),
                std::move(slopes)};
    }

    const auto chord = internal::ChordParameters(lateral, vertical);
    const NaturalCubicSpline y(chord, lateral), z(chord, vertical);
    WheelProfileControlNodes nodes;
    nodes.total_arc_length_meters = EstimateLength(y, z);
    // For comparison with SIMPACK, use one more segment for the wheel than for
    // the rail at the same estimated length and rescan step.
    const double segments = std::floor(nodes.total_arc_length_meters / step) +
                            (authored.role() == ProfileRole::kWheel ? 1 : 0);
    if (!(segments >= 1 && segments < static_cast<double>(nodes.lateral_meters.max_size()))) {
        Reject("the rescan step gives no usable segment count for '" + authored.identifier() + "'");
    }

    const std::size_t count = static_cast<std::size_t>(segments) + 1;
    nodes.lateral_meters.resize(count);
    nodes.vertical_meters.resize(count);
    nodes.height_slope.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const double t = chord.back() * (static_cast<double>(i) / segments);
        nodes.lateral_meters[i] = y.Evaluate(t);
        nodes.vertical_meters[i] = z.Evaluate(t);
        nodes.height_slope[i] = z.EvaluateFirstDerivative(t) / y.EvaluateFirstDerivative(t);
    }
    return nodes;
}

WheelProfileControlNodes LayNodes(const ProfilePoints& authored, WheelSide side, double step) {
    auto nodes = Rescan(authored, step);
    if (side == WheelSide::kLeft) {
        std::ranges::reverse(nodes.lateral_meters);
        std::ranges::reverse(nodes.vertical_meters);
        std::ranges::reverse(nodes.height_slope);
        for (double& y : nodes.lateral_meters) y = -y;
        for (double& slope : nodes.height_slope) slope = -slope;
    }
    return nodes;
}

}  // namespace

WheelProfilePreprocessing::WheelProfilePreprocessing(
    WheelProfilePreprocessingConfiguration configuration)
    : step_meters_(configuration.equal_arc_length_rescan_step_meters) {
    if (!std::isfinite(step_meters_) || step_meters_ < 0.0) {
        Reject("the rescan step must be finite and not negative");
    }
}

WheelProfileControlNodes WheelProfilePreprocessing::LayControlNodes(
    const ProfilePoints& authored, WheelSide side) const {
    if (authored.role() != ProfileRole::kWheel) {
        Reject("'" + authored.identifier() + "' is a rail profile, expected a wheel profile");
    }
    return LayNodes(authored, side, step_meters_);
}

WheelProfileControlNodes WheelProfilePreprocessing::LayRailControlNodes(
    const ProfilePoints& authored, WheelSide side) const {
    if (authored.role() != ProfileRole::kRail) {
        Reject("'" + authored.identifier() + "' is a wheel profile, expected a rail profile");
    }
    return LayNodes(authored, side, step_meters_);
}

}  // namespace orvd::wheel_rail_contact
