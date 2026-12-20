#include <cmath>
#include <cstddef>
#include <cstdio>
#include <exception>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/wheel_rail_contact/natural_cubic_spline.h"
#include "orvd/wheel_rail_contact/profile_arc_length.h"
#include "orvd/wheel_rail_contact/profile_points.h"
#include "orvd/wheel_rail_contact/wheel_profile_preprocessing.h"

namespace {

using orvd::wheel_rail_contact::AccumulateProfileArcLength;
using orvd::wheel_rail_contact::FindLateralCoordinateAtArcLength;
using orvd::wheel_rail_contact::NaturalCubicSpline;
using orvd::wheel_rail_contact::ProfilePoints;
using orvd::wheel_rail_contact::ProfileRole;
using orvd::wheel_rail_contact::WheelProfileControlNodes;
using orvd::wheel_rail_contact::WheelProfilePreprocessing;
using orvd::wheel_rail_contact::WheelProfilePreprocessingConfiguration;
using orvd::wheel_rail_contact::WheelSide;

int failures = 0;

void Require(bool condition, std::string_view what) {
    if (!condition) {
        std::fprintf(stderr, "wheel profile preprocessing: %.*s\n",
                     static_cast<int>(what.size()), what.data());
        ++failures;
    }
}

void RequireRefusal(const std::function<void()>& action, std::string_view fragment,
                    std::string_view what) {
    try {
        action();
    } catch (const std::exception& error) {
        if (std::string(error.what()).find(fragment) == std::string::npos) {
            std::fprintf(stderr,
                         "wheel profile preprocessing: %.*s was refused for "
                         "another reason: %s\n",
                         static_cast<int>(what.size()), what.data(), error.what());
            ++failures;
        }
        return;
    }
    Require(false, what);
}

void CheckMirror(const WheelProfileControlNodes& right, const WheelProfileControlNodes& left) {
    if (right.lateral_meters.size() != left.lateral_meters.size()) {
        Require(false, "the two sides received different numbers of nodes");
        return;
    }
    Require(left.total_arc_length_meters == right.total_arc_length_meters,
            "the two sides measured different curve lengths");
    for (std::size_t i = 0; i < left.lateral_meters.size(); ++i) {
        const std::size_t opposite = right.lateral_meters.size() - 1 - i;
        Require(left.lateral_meters[i] == -right.lateral_meters[opposite] &&
                    left.vertical_meters[i] == right.vertical_meters[opposite] &&
                    left.height_slope[i] == -right.height_slope[opposite],
                "the two sides do not mirror each other in position and slope");
    }
}

void CheckControlNodes() {
    // The same three points on both surfaces, with chords of 5 and 15 mm.
    const std::vector<double> y{0.0, 0.003, 0.018}, z{0.0, 0.004, 0.004};
    const auto wheel = ProfilePoints::FromAuthoredOrder(ProfileRole::kWheel, "wheel", y, z);
    const auto rail = ProfilePoints::FromAuthoredOrder(ProfileRole::kRail, "rail", y, z);
    const WheelProfilePreprocessing plain{WheelProfilePreprocessingConfiguration{}};
    const WheelProfilePreprocessing rescan{WheelProfilePreprocessingConfiguration{0.0029}};
    Require(plain.step_meters() == 0.0 && rescan.step_meters() == 0.0029,
            "a configuration did not retain its rescan step");

    const auto original = plain.LayControlNodes(wheel, WheelSide::kRight);
    Require(original.lateral_meters == y && original.vertical_meters == z &&
                original.height_slope == NaturalCubicSpline(y, z).nodal_slopes() &&
                original.total_arc_length_meters == 0.0,
            "a zero step did not preserve the original nodes with their natural slopes");
    CheckMirror(original, plain.LayRailControlNodes(rail, WheelSide::kLeft));

    const auto tread = rescan.LayControlNodes(wheel, WheelSide::kRight);
    const auto head = rescan.LayRailControlNodes(rail, WheelSide::kRight);
    CheckMirror(tread, rescan.LayControlNodes(wheel, WheelSide::kLeft));
    CheckMirror(head, rescan.LayRailControlNodes(rail, WheelSide::kLeft));

    // The length of six chords of the parametric cubic is 20.5442 mm.
    // The original 20 mm polygon alone would give one fewer segment here.
    Require(std::abs(tread.total_arc_length_meters - 0.020544211552132225) < 1.0e-16 &&
                head.total_arc_length_meters == tread.total_arc_length_meters,
            "the rescan estimated the length on the wrong grid");
    Require(tread.lateral_meters.size() == 9 && head.lateral_meters.size() == 8,
            "expected eight wheel segments and seven rail segments");
    Require(tread.lateral_meters.front() == y.front() && tread.lateral_meters.back() == y.back() &&
                tread.vertical_meters.front() == z.front() && tread.vertical_meters.back() == z.back(),
            "the rescan moved a physical endpoint");

    // In units of the first chord, the first span has y=(11t+t^3)/4 and
    // z=(9t-t^3)/2 mm. The wheel grid samples it at t=0, 1/2 and 1.
    Require(std::abs(tread.lateral_meters.at(1) - 0.00140625) < 1.0e-17 &&
                std::abs(tread.vertical_meters.at(1) - 0.0021875) < 1.0e-17 &&
                std::abs(tread.height_slope.at(1) - 66.0 / 47.0) < 1.0e-14 &&
                std::abs(tread.lateral_meters.at(2) - y[1]) < 1.0e-17 &&
                std::abs(tread.height_slope.at(2) - 6.0 / 7.0) < 1.0e-14,
            "the rescan lost the parametric spline or its slope dz/dy");

    const auto reversed = ProfilePoints::FromAuthoredOrder(
        ProfileRole::kWheel, "reversed", {y.rbegin(), y.rend()}, {z.rbegin(), z.rend()});
    const auto backward = rescan.LayControlNodes(reversed, WheelSide::kRight);
    Require(tread.lateral_meters == backward.lateral_meters &&
                tread.vertical_meters == backward.vertical_meters &&
                tread.height_slope == backward.height_slope,
            "the authored direction changed the rescan");

    RequireRefusal([&] { (void)rescan.LayControlNodes(rail, WheelSide::kRight); },
                   "is a rail profile", "a rail profile handed to a wheel preparation");
    RequireRefusal([&] { (void)rescan.LayRailControlNodes(wheel, WheelSide::kRight); },
                   "is a wheel profile", "a wheel profile handed to a rail preparation");
}

void CheckIntegerSegmentCount() {
    const WheelProfilePreprocessing rescan{WheelProfilePreprocessingConfiguration{0.03125}};
    const auto segment = [](ProfileRole role) {
        return ProfilePoints::FromAuthoredOrder(role, "flat", {0.0, 0.125}, {0.0, 0.0});
    };
    const auto wheel = rescan.LayControlNodes(segment(ProfileRole::kWheel), WheelSide::kRight);
    const auto rail = rescan.LayRailControlNodes(segment(ProfileRole::kRail), WheelSide::kRight);
    Require(wheel.lateral_meters.size() == 6 && rail.lateral_meters.size() == 5,
            "an exact number of steps still gives the wheel one additional segment");
}

}  // namespace

int main() {
    CheckControlNodes();
    CheckIntegerSegmentCount();

    RequireRefusal(
        [] {
            (void)ProfilePoints::FromAuthoredOrder(ProfileRole::kWheel, "zigzag_wheel",
                                                    {0.0, 0.02, 0.01}, {0.0, -0.001, -0.002});
        },
        "one lateral direction", "a profile whose authored lateral coordinate doubles back");
    RequireRefusal(
        [] { (void)WheelProfilePreprocessing(WheelProfilePreprocessingConfiguration{-0.001}); },
        "not negative", "a negative rescan step");
    RequireRefusal(
        [] {
            (void)WheelProfilePreprocessing(
                WheelProfilePreprocessingConfiguration{std::numeric_limits<double>::infinity()});
        },
        "finite", "an infinite rescan step");

    {
        // The arc-length primitive on its own. A straight segment's length is
        // its chord, which is the one case with an answer in closed form.
        const std::vector<double> knots{0.0, 1.0, 2.0, 3.0};
        const std::vector<double> values{0.0, 0.5, 1.0, 1.5};
        const NaturalCubicSpline straight(knots, values);
        const double expected = 3.0 * std::hypot(1.0, 0.5);
        const std::vector<double> cumulative =
            AccumulateProfileArcLength(straight, knots);
        Require(std::abs(cumulative.back() - expected) < 1.0e-12,
                "the arc length of a straight profile is not its chord");
        Require(cumulative.front() == 0.0,
                "the cumulative arc length does not start at zero");

        const double halfway = FindLateralCoordinateAtArcLength(
            straight, knots, cumulative, 0.5 * expected);
        Require(std::abs(halfway - 1.5) < 1.0e-12,
                "the halfway point of a straight profile is not its midpoint");
        RequireRefusal(
            [&] {
                (void)FindLateralCoordinateAtArcLength(straight, knots, cumulative,
                                                       2.0 * expected);
            },
            "outside the curve's range", "an arc length beyond the profile");
    }

    if (failures != 0) {
        return 1;
    }
    std::puts("wheel profile preprocessing verified");
    return 0;
}
