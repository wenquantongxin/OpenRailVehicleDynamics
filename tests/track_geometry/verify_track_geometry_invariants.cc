// G47 gates 1 and 3: the geometric invariants of a line, and the sign and
// magnitude relation between the track frame's pitch and the grade.
//
// Three tolerance budgets appear below and none of them stands in for another.
// A closed-form comparison gets a small multiple of the machine epsilon. A
// central difference gets a budget built from its own step and truncation
// order. A stretch whose position comes from quadrature is compared against the
// same geometry built at a quarter of the node spacing, which is a convergence
// statement about the rule rather than an accuracy claim pulled from the air.

#include <Eigen/Dense>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "orvd/track_geometry/track_geometry.h"
#include "orvd/track_geometry/track_inertial_frame.h"
#include "track_geometry/track_geometry_test_lines.h"

namespace {

using orvd::track_geometry::GravitationalAccelerationInInertial;
using orvd::track_geometry::CircularVerticalCurveSegment;
using orvd::track_geometry::TrackGeometry;
using orvd::track_geometry::TrackScalarProfile;
using orvd::track_geometry::TrackScalarSegment;
using orvd::track_geometry::TrackSeamTransition;
using orvd::track_geometry::TrackStationRegion;
using orvd::track_geometry::TrackVerticalProfile;
namespace lines = orvd::track_geometry::test_lines;

int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (!condition) {
        std::printf("FAIL %s\n", description.c_str());
        ++failure_count;
    }
}

constexpr double kMachine = std::numeric_limits<double>::epsilon();

// A closed-form comparison: a small multiple of the machine epsilon, scaled by
// the magnitude being compared.
bool NearExact(double measured, double expected, double units_in_last_place) {
    const double bound =
        units_in_last_place * kMachine * std::max(1.0, std::abs(expected));
    return std::abs(measured - expected) <= bound;
}

void CheckCircularCurvatureOutsideSeamWindows() {
    const TrackGeometry line = lines::MakeSeamLine();
    const double curvature = 1.0 / lines::kCanonicalRadiusMeters;
    const double window_half = 0.5 * lines::kSeamWindowLengthMeters;
    const double interior_start = lines::kSeamBoundaryMeters + window_half;

    bool all_exact = true;
    for (int step = 0; step <= 40; ++step) {
        const double station =
            interior_start +
            (line.end_track_station_meters() - interior_start) *
                static_cast<double>(step) / 40.0;
        if (!NearExact(line.CurvatureRadiansPerMeter(station), curvature, 4.0)) {
            all_exact = false;
        }
    }
    Expect(all_exact,
           "the circular curvature is the reciprocal of the radius at every "
           "station of the interior interval left after the declared seam "
           "window is removed");

}

void CheckCircularPositionAgainstClosedForm() {
    const TrackGeometry line = lines::MakeCanonicalLine();
    const double radius = lines::kCanonicalRadiusMeters;
    const double start = lines::kCanonicalCircularStartMeters;
    const Eigen::Vector3d origin =
        line.CenterlinePositionInInertialMeters(start);
    const double heading_at_start = line.HeadingRadians(start);

    bool all_exact = true;
    for (int step = 1; step <= 20; ++step) {
        const double arc = (lines::kCanonicalCircularLengthMeters *
                            static_cast<double>(step)) /
                           20.0;
        const double station = start + arc;
        const double turn = arc / radius;
        // The exact planar displacement of a circular arc, written here rather
        // than read back out of the library.
        const double expected_x =
            radius * (std::sin(heading_at_start + turn) -
                      std::sin(heading_at_start));
        const double expected_y =
            radius * (std::cos(heading_at_start) -
                      std::cos(heading_at_start + turn));
        const Eigen::Vector3d moved =
            line.CenterlinePositionInInertialMeters(station) - origin;
        if (!NearExact(moved.x(), expected_x, 64.0) ||
            !NearExact(moved.y(), expected_y, 64.0)) {
            all_exact = false;
        }
    }
    Expect(all_exact,
           "the planar displacement along the circular stretch matches the "
           "closed-form arc to a small multiple of the machine epsilon");
}

// Every line above curves to the right. A left-hand curve is the same line
// reflected in the plane of the start, and nothing in the integration should
// prefer one sense over the other. This is an algebraic symmetry checked to a
// machine-precision budget, not a bitwise-output contract on libm.
void CheckLeftHandCurveMirrorsTheRightHandOne() {
    const double curvature = 1.0 / lines::kCanonicalRadiusMeters;
    const auto build = [](double signed_curvature, double superelevation) {
        return TrackGeometry(
            TrackScalarProfile::Curvature(
                0.0,
                {lines::Constant(50.0, 0.0),
                 lines::Blend(50.0, 0.0, signed_curvature),
                 lines::Constant(200.0, signed_curvature)},
                {}),
            TrackScalarProfile::Superelevation(
                0.0,
                {lines::Constant(50.0, 0.0),
                 lines::Blend(50.0, 0.0, superelevation),
                 lines::Constant(200.0, superelevation)},
                {}),
            TrackVerticalProfile(0.0,
                                 {lines::ConstantGrade(300.0, 0.02)}, {}),
            lines::kSuperelevationReferenceBaselengthMeters,
            lines::kNodeSpacingMeters);
    };
    const TrackGeometry right =
        build(curvature, lines::kCanonicalSuperelevationMeters);
    const TrackGeometry left =
        build(-curvature, -lines::kCanonicalSuperelevationMeters);

    bool mirrors = true;
    for (int step = 0; step <= 30; ++step) {
        const double station = 10.0 * static_cast<double>(step);
        const Eigen::Vector3d a =
            right.CenterlinePositionInInertialMeters(station);
        const Eigen::Vector3d b =
            left.CenterlinePositionInInertialMeters(station);
        if (!NearExact(a.x(), b.x(), 128.0) ||
            !NearExact(a.y(), -b.y(), 128.0) ||
            !NearExact(a.z(), b.z(), 128.0)) {
            mirrors = false;
        }
        const double roll_right = right.TrackRollRadians(station);
        const double roll_left = left.TrackRollRadians(station);
        if (!NearExact(roll_right, -roll_left, 16.0)) {
            mirrors = false;
        }
        if (!NearExact(right.SuperelevationMeters(station),
                       -left.SuperelevationMeters(station), 16.0)) {
            mirrors = false;
        }
    }
    Expect(mirrors,
           "a left-hand curve reflects the right-hand one to machine precision "
           "in "
           "the lateral coordinate, in position, in superelevation and in the "
           "roll angle it implies");
}

void CheckPlanarUnitSpeedAndGradeDerivative() {
    const TrackGeometry line = lines::MakeSteepConstantLine(0.30, 0.10);
    bool planar_unit = true;
    bool vertical_matches = true;
    for (int step = 0; step <= 20; ++step) {
        const double station = 10.0 + 12.0 * static_cast<double>(step);
        const Eigen::Vector3d derivative =
            line.CenterlineDerivativeInInertialMetersPerMeter(station);
        if (!NearExact(std::hypot(derivative.x(), derivative.y()), 1.0, 4.0)) {
            planar_unit = false;
        }
        if (!NearExact(derivative.z(), -line.CenterlineUpwardGrade(station),
                       4.0)) {
            vertical_matches = false;
        }
    }
    Expect(planar_unit,
           "the horizontal projection of the centerline derivative is a unit "
           "vector, because the station is planar projected mileage");
    // The competing answer is the unit tangent, whose horizontal part is
    // shorter by the tangent norm. Stating the full norm separately is what
    // makes the line above a claim about which of the two is returned rather
    // than a restatement of the Pythagorean identity.
    const Eigen::Vector3d at_midline =
        line.CenterlineDerivativeInInertialMetersPerMeter(150.0);
    const double tangent_norm = std::sqrt(1.0 + 0.30 * 0.30);
    Expect(NearExact(at_midline.norm(), tangent_norm, 8.0),
           "the full three-dimensional derivative has norm sqrt(1 + grade^2), "
           "so it is dr/ds and not the normalised tangent");
    Expect(vertical_matches,
           "the vertical component of the centerline derivative is the "
           "negated grade, because the inertial frame has its z axis downward");

    // The same statement recovered from positions instead of from the
    // derivative entry, on a finite-difference budget.
    const double step_meters = 1.0e-4;
    const double station = 150.0;
    const double forward =
        line.CenterlinePositionInInertialMeters(station + step_meters).z();
    const double backward =
        line.CenterlinePositionInInertialMeters(station - step_meters).z();
    const double measured = (forward - backward) / (2.0 * step_meters);
    // Central difference: truncation of order step squared times the third
    // derivative, plus rounding of order epsilon over step.
    const double budget = step_meters * step_meters + kMachine / step_meters;
    Expect(std::abs(measured + line.CenterlineUpwardGrade(station)) <= budget,
           "the vertical rate recovered from positions by central difference "
           "is the negated grade, within the finite-difference budget");
}

void CheckCombinedPlanVerticalAndSuperelevationGeometry() {
    constexpr double kLengthMeters = 120.0;
    constexpr double kPlanRadiusMeters = 300.0;
    constexpr double kStartGrade = 0.01;
    constexpr double kEndGrade = 0.03;
    constexpr double kStationMeters = 47.0;
    const TrackGeometry line(
        TrackScalarProfile::Curvature(
            0.0,
            {lines::Constant(kLengthMeters, 1.0 / kPlanRadiusMeters)}, {}),
        TrackScalarProfile::Superelevation(
            0.0,
            {lines::Constant(kLengthMeters,
                             lines::kCanonicalSuperelevationMeters)},
            {}),
        TrackVerticalProfile(
            0.0,
            {CircularVerticalCurveSegment{kLengthMeters, kStartGrade,
                                           kEndGrade}},
            {}),
        lines::kSuperelevationReferenceBaselengthMeters, 20.0);

    const double start_angle = std::atan(kStartGrade);
    const double end_angle = std::atan(kEndGrade);
    const double vertical_radius =
        kLengthMeters / (std::sin(end_angle) - std::sin(start_angle));
    const double sine_angle =
        std::sin(start_angle) + kStationMeters / vertical_radius;
    const double expected_grade = std::tan(std::asin(sine_angle));
    const double expected_heading = kStationMeters / kPlanRadiusMeters;
    const Eigen::Vector3d expected_derivative(
        std::cos(expected_heading), std::sin(expected_heading),
        -expected_grade);
    const Eigen::Vector3d derivative =
        line.CenterlineDerivativeInInertialMetersPerMeter(kStationMeters);
    Expect((derivative - expected_derivative).norm() <= 32.0 * kMachine,
           "non-zero plan curvature and a CIR combine through their shared "
           "projected station without changing either scalar formula");

    const auto frame = line.EvaluateTrackFrame(kStationMeters);
    const Eigen::Matrix3d& rotation =
        frame.pose().rotation_inertial_from_track();
    Expect((rotation.transpose() * rotation - Eigen::Matrix3d::Identity())
                   .norm() <= 32.0 * kMachine &&
               NearExact(rotation.determinant(), 1.0, 32.0) &&
               (rotation.col(0) - expected_derivative.normalized()).norm() <=
                   32.0 * kMachine,
           "a simultaneous CIR and centerline superelevation produce one "
           "right-handed orthonormal track frame on the three-dimensional "
           "centerline tangent");

    const Eigen::Vector3d nearby_point =
        frame.pose().origin_in_inertial_meters() + 0.2 * rotation.col(1) -
        0.1 * rotation.col(2);
    const auto projected = line.ProjectPointOntoSeededBranch(
        nearby_point, kStationMeters + 0.2);
    Expect(std::abs(projected.track_station_meters() - kStationMeters) <=
               2.0e-11,
           "local projection remains on the same branch when plan curvature, "
           "CIR grade and centerline superelevation are all non-zero");
}

void CheckTrackFrameLongitudinalAxis() {
    const TrackGeometry line = lines::MakeCanonicalLine();
    bool matches = true;
    for (int step = 0; step <= 40; ++step) {
        const double station = 10.0 * static_cast<double>(step);
        const auto kinematics = line.EvaluateTrackFrame(station);
        const Eigen::Vector3d expected =
            kinematics.centerline_derivative_in_inertial_meters_per_meter()
                .normalized();
        const Eigen::Vector3d measured =
            kinematics.pose().rotation_inertial_from_track().col(0);
        if ((measured - expected).cwiseAbs().maxCoeff() > 8.0 * kMachine) {
            matches = false;
        }
    }
    Expect(matches,
           "the track frame's longitudinal axis is the normalised full "
           "three-dimensional centerline derivative, not its horizontal part");
}

void CheckTransitionIsHermiteCubic() {
    const TrackGeometry line = lines::MakeCanonicalLine();
    const double curvature = 1.0 / lines::kCanonicalRadiusMeters;
    const double start = lines::kCanonicalTransitionStartMeters;
    const double length = lines::kCanonicalTransitionLengthMeters;

    // The end-point first derivatives both vanish for a Hermite cubic, so on
    // their own they cannot tell this blend apart from a raised cosine or a
    // quintic. The interior point is what pins the identity.
    Expect(NearExact(line.CurvatureRadiansPerMeter(start + 0.25 * length),
                     0.0 + (5.0 / 32.0) * curvature, 8.0),
           "the transition curvature at a quarter of its length is the Hermite "
           "cubic value, which distinguishes this blend from other shapes that "
           "share its end conditions");
}

// The seam cubic has to reach the centerline, not merely exist inside the
// profile. A continuity probe across the window edges of this fixture would say
// nothing: both sides of both edges are constant there, so every one-sided pair
// agrees whether or not the window was ever built. What separates a working
// seam from a missing one is the heading it integrates to, and the position and
// pose that heading produces.
void CheckSeamCubicEntersTheCenterline() {
    const TrackGeometry line = lines::MakeSeamLine();
    const double curvature = 1.0 / lines::kCanonicalRadiusMeters;
    const double window = lines::kSeamWindowLengthMeters;
    const double window_start = lines::kSeamBoundaryMeters - 0.5 * window;
    const double window_end = lines::kSeamBoundaryMeters + 0.5 * window;

    // The cubic that matches (0, 0) on the left and (curvature, 0) on
    // the right, written out here instead of read back out of the library.
    const auto expected_curvature = [curvature, window_start, window](double s) {
        const double x = (s - window_start) / window;
        return curvature * x * x * (3.0 - 2.0 * x);
    };
    const auto expected_heading = [curvature, window_start, window](double s) {
        const double x = (s - window_start) / window;
        return curvature * window * x * x * x * (1.0 - 0.5 * x);
    };

    const double quarter = window_start + 0.25 * window;
    Expect(NearExact(line.CurvatureRadiansPerMeter(quarter),
                     expected_curvature(quarter), 16.0),
           "the seam curvature at a quarter of the window is the cubic value");
    const double measured_heading = line.HeadingRadians(window_end);
    Expect(NearExact(measured_heading, expected_heading(window_end), 64.0),
           "the heading at the window end is the exact integral of the cubic");
    const double boundary_heading =
        line.HeadingRadians(lines::kSeamBoundaryMeters);
    Expect(NearExact(boundary_heading,
                     expected_heading(lines::kSeamBoundaryMeters), 64.0),
           "and the heading half way through the window is too, which a line "
           "whose curvature only switched on at the boundary would not give");
    // The position the same heading produces, integrated independently by
    // composite Simpson. Everything before the window is straight and level, so
    // the centerline enters the window at (window_start, 0, 0).
    constexpr int kIntervals = 6000;
    const double step = window / static_cast<double>(kIntervals);
    double horizontal_x = 0.0;
    double horizontal_y = 0.0;
    for (int index = 0; index <= kIntervals; ++index) {
        const double station = window_start + step * static_cast<double>(index);
        const double weight = (index == 0 || index == kIntervals) ? 1.0
                              : (index % 2 == 1)                  ? 4.0
                                                                  : 2.0;
        horizontal_x += weight * std::cos(expected_heading(station));
        horizontal_y += weight * std::sin(expected_heading(station));
    }
    horizontal_x *= step / 3.0;
    horizontal_y *= step / 3.0;
    const Eigen::Vector3d measured =
        line.CenterlinePositionInInertialMeters(window_end);
    Expect(std::abs(measured.x() - (window_start + horizontal_x)) <= 1.0e-11 &&
               std::abs(measured.y() - horizontal_y) <= 1.0e-11,
           "the centerline through the seam window matches an independent "
           "quadrature of the cubic heading, so the window is integrated "
           "rather than stepped over");
    const Eigen::Vector3d longitudinal =
        line.EvaluateTrackFrame(lines::kSeamBoundaryMeters)
            .pose()
            .rotation_inertial_from_track()
            .col(0);
    Expect(NearExact(longitudinal.x(), std::cos(boundary_heading), 16.0) &&
               NearExact(longitudinal.y(), std::sin(boundary_heading), 16.0),
           "the track frame inside the window carries the seam heading, so the "
           "window reaches the pose and not only the profile");

    const Eigen::Vector3d expected_centerline(
        window_start + horizontal_x, horizontal_y, 0.0);
    const Eigen::Vector3d expected_right(-std::sin(measured_heading),
                                         std::cos(measured_heading), 0.0);
    const auto projection = line.ProjectPointOntoSeededBranch(
        expected_centerline + 0.2 * expected_right, window_end);
    Expect(std::abs(projection.track_station_meters() - window_end) <= 1.0e-10,
           "the seam centerline also reaches the local projection path");
}

struct HermiteCubicValues {
    double value;
    double first_derivative;
    double second_derivative;
};

HermiteCubicValues EvaluateIndependentHermiteCubic(
    double local_station_meters, double length_meters, double start_value,
    double end_value) {
    const double normalised = local_station_meters / length_meters;
    const double change = end_value - start_value;
    return HermiteCubicValues{
        start_value +
            change * (3.0 * normalised * normalised -
                      2.0 * normalised * normalised * normalised),
        change * (6.0 * normalised - 6.0 * normalised * normalised) /
            length_meters,
        change * (6.0 - 12.0 * normalised) /
            (length_meters * length_meters)};
}

void CheckSuperelevationSeam() {
    constexpr double kFirstLength = 4.0;
    constexpr double kSecondLength = 5.0;
    constexpr double kBoundary = kFirstLength;
    constexpr double kWindowLength = 2.0;
    constexpr double kWindowStart = kBoundary - 0.5 * kWindowLength;
    constexpr double kWindowEnd = kBoundary + 0.5 * kWindowLength;
    constexpr double kFirstStart = 0.2;
    constexpr double kBoundaryValue = 1.4;
    constexpr double kSecondEnd = -0.7;

    TrackSeamTransition seam;
    seam.preceding_segment_index = 0;
    seam.window_length_meters = kWindowLength;
    const auto profile = TrackScalarProfile::Superelevation(
        0.0,
        {lines::Blend(kFirstLength, kFirstStart, kBoundaryValue),
         lines::Blend(kSecondLength, kBoundaryValue, kSecondEnd)},
        {seam});

    // Interior values from the eight endpoint constraints, including the
    // nonzero third derivatives of both raw cubics.
    Expect(NearExact(profile.Value(3.5), 1725667.0 / 1280000.0, 256.0) &&
               NearExact(profile.Value(4.5), 13727309.0 / 10240000.0, 256.0),
           "superelevation seam must match both third derivatives");

    const HermiteCubicValues left = EvaluateIndependentHermiteCubic(
        kWindowStart, kFirstLength, kFirstStart, kBoundaryValue);
    const HermiteCubicValues right = EvaluateIndependentHermiteCubic(
        kWindowEnd - kBoundary, kSecondLength, kBoundaryValue, kSecondEnd);
    const auto matches = [&profile](double station,
                                    const HermiteCubicValues& expected,
                                    const char* side) {
        Expect(NearExact(profile.Value(station), expected.value, 256.0),
               std::string("the septic seam matches the independent value at ") +
                   side);
        Expect(NearExact(profile.FirstDerivativePerMeter(station),
                         expected.first_derivative, 512.0),
               std::string("the septic seam matches the independent first "
                           "derivative at ") +
                   side);
        Expect(NearExact(profile.SecondDerivativePerMeterSquared(station),
                         expected.second_derivative, 2048.0),
               std::string("the septic seam matches the independent second "
                           "derivative at ") +
                   side);
    };
    // Piece lookup selects the seam at its left endpoint and the raw right
    // segment at its right endpoint. The neighbouring nextafter probes verify
    // the other one-sided values without using a finite-difference tolerance.
    matches(kWindowStart, left, "the window start");
    matches(std::nextafter(kWindowStart, -std::numeric_limits<double>::infinity()),
            left, "the raw side immediately before the window");
    matches(kWindowEnd, right, "the raw side at the window end");
    matches(std::nextafter(kWindowEnd, -std::numeric_limits<double>::infinity()),
            right, "the seam side immediately before the window end");
}

void CheckQuadratureConvergence() {
    // The same line at three node spacings. Two things have to hold, and only
    // the pair of them is a convergence statement: refining must move the
    // centerline by very little, and refining again must not move it by more.
    // The second half is the one with teeth. The horizontal position is a
    // running sum over the nodes, so a formulation that loses digits per step
    // gets worse as the spacing shrinks even while the quadrature itself
    // improves, and only the second refinement exposes that.
    const double curvature = 1.0 / lines::kCanonicalRadiusMeters;
    const auto build = [curvature](double spacing) {
        auto curvature_profile = TrackScalarProfile::Curvature(
            0.0,
            {lines::Constant(50.0, 0.0), lines::Blend(50.0, 0.0, curvature),
             lines::Constant(200.0, curvature),
             lines::Blend(50.0, curvature, 0.0), lines::Constant(50.0, 0.0)},
            {});
        auto superelevation_profile = TrackScalarProfile::Superelevation(
            0.0, {lines::Constant(400.0, 0.0)}, {});
        TrackVerticalProfile grade_profile(
            0.0, {lines::ConstantGrade(400.0, 0.0)}, {});
        return TrackGeometry(std::move(curvature_profile),
                             std::move(superelevation_profile),
                             std::move(grade_profile),
                             lines::kSuperelevationReferenceBaselengthMeters,
                             spacing);
    };
    const TrackGeometry coarse = build(lines::kNodeSpacingMeters);
    const TrackGeometry fine = build(lines::kNodeSpacingMeters / 4.0);
    const TrackGeometry finer = build(lines::kNodeSpacingMeters / 16.0);

    const auto worst_planar_gap = [](const TrackGeometry& first,
                                     const TrackGeometry& second) {
        double worst = 0.0;
        for (int step = 0; step <= 80; ++step) {
            const double station = 5.0 * static_cast<double>(step);
            const Eigen::Vector3d a =
                first.CenterlinePositionInInertialMeters(station);
            const Eigen::Vector3d b =
                second.CenterlinePositionInInertialMeters(station);
            worst = std::max(worst, std::hypot(a.x() - b.x(), a.y() - b.y()));
        }
        return worst;
    };
    const double first_refinement = worst_planar_gap(coarse, fine);
    const double second_refinement = worst_planar_gap(fine, finer);

    Expect(first_refinement <= 1.0e-12,
           "refining the node spacing fourfold moves the planar centerline by "
           "less than a picometre over a four hundred metre line");
    Expect(second_refinement <= 1.0e-12,
           "refining it fourfold again moves it no more");
    Expect(second_refinement <= 2.0 * first_refinement + 1.0e-15,
           "the movement does not grow as the spacing shrinks, so what is left "
           "is the rounding floor of the accumulation rather than a per-step "
           "loss of significance that a finer grid would multiply");
}

void CheckDefinitionBoundsAndSuperelevationRefusals() {
    // Keep all three definition-boundary quantities non-zero so this fixture
    // distinguishes holding the boundary pose from continuing curvature or
    // either profile rate beyond the finite asset.
    const TrackGeometry line(
        TrackScalarProfile::Curvature(0.0, {lines::Constant(100.0, 1.0 / 300.0)}, {}),
        TrackScalarProfile::Superelevation(0.0, {lines::Constant(100.0, 0.06)}, {}),
        TrackVerticalProfile(0.0,
                             {lines::ConstantGrade(100.0, 0.015)}, {}),
        lines::kSuperelevationReferenceBaselengthMeters, 0.5);
    const auto check_continuation = [&](double boundary, double outside,
                                        TrackStationRegion expected_region,
                                        const char* side) {
        const auto boundary_frame = line.EvaluateTrackFrame(boundary);
        const auto outside_frame = line.EvaluateTrackFrame(outside);
        const double delta = outside - boundary;
        const Eigen::Vector3d expected_position =
            boundary_frame.pose().origin_in_inertial_meters() +
            delta * boundary_frame
                        .centerline_derivative_in_inertial_meters_per_meter();
        const double position_scale = std::max(1.0, expected_position.norm());
        Expect((outside_frame.pose().origin_in_inertial_meters() -
                expected_position)
                       .norm() <=
                   64.0 * kMachine * position_scale,
               std::string("the ") + side +
                   " continuation follows the boundary's three-dimensional "
                   "tangent");
        Expect((outside_frame.pose().rotation_inertial_from_track() -
                boundary_frame.pose().rotation_inertial_from_track())
                       .norm() <=
                   32.0 * kMachine,
               std::string("the ") + side +
                   " continuation holds the boundary track orientation");
        Expect((outside_frame
                    .centerline_derivative_in_inertial_meters_per_meter() -
                boundary_frame
                    .centerline_derivative_in_inertial_meters_per_meter())
                       .norm() <=
                   16.0 * kMachine,
               std::string("the ") + side +
                   " continuation keeps one constant tangent");
        Expect(outside_frame
                       .track_frame_rotation_rate_in_inertial_radians_per_meter()
                       .isZero(0.0),
               std::string("the ") + side +
                   " continuation has no curvature, grade-rate or "
                   "superelevation-rate rotation");
        Expect(line.CurvatureRadiansPerMeter(outside) == 0.0,
               std::string("the ") + side +
                   " continuation has exactly zero curvature");
        Expect(line.CenterlineUpwardGrade(outside) ==
                       line.CenterlineUpwardGrade(boundary) &&
                   line.SuperelevationMeters(outside) ==
                       line.SuperelevationMeters(boundary),
               std::string("the ") + side +
                   " continuation holds the boundary grade and "
                   "superelevation");
        Expect(line.ClassifyTrackStation(outside) == expected_region,
               std::string("the ") + side +
                   " continuation remains distinguishable from the base-track "
                   "definition interval");
    };
    check_continuation(line.start_track_station_meters(),
                       line.start_track_station_meters() - 12.5,
                       TrackStationRegion::kBeforeDefinedInterval, "left");
    check_continuation(line.end_track_station_meters(),
                       line.end_track_station_meters() + 18.0,
                       TrackStationRegion::kAfterDefinedInterval, "right");
    Expect(line.ClassifyTrackStation(line.start_track_station_meters()) ==
                   TrackStationRegion::kWithinDefinedInterval &&
               line.ClassifyTrackStation(line.end_track_station_meters()) ==
                   TrackStationRegion::kWithinDefinedInterval,
           "the two definition-boundary stations belong to the base-track "
           "definition interval");

    bool refused_non_finite = false;
    try {
        (void)line.CurvatureRadiansPerMeter(
            std::numeric_limits<double>::quiet_NaN());
    } catch (const std::invalid_argument&) {
        refused_non_finite = true;
    }
    Expect(refused_non_finite, "a non-finite station is refused");

    // The counter-example fixture the gate calls for: an illegal input rather
    // than a temporarily broken product source.
    bool refused_superelevation = false;
    try {
        auto curvature_profile = TrackScalarProfile::Curvature(
            0.0, {lines::Constant(100.0, 0.0)}, {});
        auto superelevation_profile = TrackScalarProfile::Superelevation(
            0.0, {lines::Constant(100.0, 1.6)}, {});
        TrackVerticalProfile grade_profile(
            0.0, {lines::ConstantGrade(100.0, 0.0)}, {});
        const TrackGeometry impossible(
            std::move(curvature_profile), std::move(superelevation_profile),
            std::move(grade_profile),
            lines::kSuperelevationReferenceBaselengthMeters,
            lines::kNodeSpacingMeters);
        (void)impossible;
    } catch (const std::invalid_argument&) {
        refused_superelevation = true;
    }
    Expect(refused_superelevation,
           "a superelevation that reaches past the reference baselength "
           "is refused at construction rather than clamped into a plausible "
           "line");

    const auto build_constant_superelevation = [](double superelevation,
                                                  double baselength) {
        return TrackGeometry(
            TrackScalarProfile::Curvature(0.0, {lines::Constant(10.0, 0.0)}, {}),
            TrackScalarProfile::Superelevation(
                0.0, {lines::Constant(10.0, superelevation)}, {}),
            TrackVerticalProfile(0.0,
                                 {lines::ConstantGrade(10.0, 0.0)}, {}),
            baselength, 1.0);
    };
    bool refused_equal_superelevation = false;
    try {
        (void)build_constant_superelevation(1.5, 1.5);
    } catch (const std::invalid_argument&) {
        refused_equal_superelevation = true;
    }
    Expect(refused_equal_superelevation,
           "a superelevation equal to the reference baselength is refused "
           "because "
           "the first-order roll kinematics are singular there");
    const auto build_seam_superelevation = [](double baselength) {
        TrackSeamTransition seam;
        seam.preceding_segment_index = 0;
        seam.window_length_meters = 1.0;
        return TrackGeometry(
            TrackScalarProfile::Curvature(0.0, {lines::Constant(2.0, 0.0)}, {}),
            TrackScalarProfile::Superelevation(
                0.0,
                {lines::Blend(1.0, 0.0, 0.9),
                 lines::Blend(1.0, 0.9, 0.0)},
                {seam}),
            TrackVerticalProfile(0.0,
                                 {lines::ConstantGrade(2.0, 0.0)}, {}),
            baselength, 2.0);
    };
    bool refused_internal_overshoot = false;
    try {
        (void)build_seam_superelevation(0.8);
    } catch (const std::invalid_argument&) {
        refused_internal_overshoot = true;
    }
    Expect(refused_internal_overshoot,
           "the superelevation bound is checked at polynomial extrema, so a "
           "septic seam cannot cross it between all sampled breakpoints");
    bool accepted_bounded_seam = true;
    try {
        (void)build_seam_superelevation(0.9);
    } catch (const std::exception&) {
        accepted_bounded_seam = false;
    }
    Expect(accepted_bounded_seam,
           "the same septic seam is accepted when its true interior maximum "
           "lies below the reference baselength");

    bool refused_domain_mismatch = false;
    try {
        auto curvature_profile = TrackScalarProfile::Curvature(
            0.0, {lines::Constant(100.0, 0.0)}, {});
        auto superelevation_profile = TrackScalarProfile::Superelevation(
            0.0, {lines::Constant(90.0, 0.0)}, {});
        TrackVerticalProfile grade_profile(
            0.0, {lines::ConstantGrade(100.0, 0.0)}, {});
        const TrackGeometry mismatched(
            std::move(curvature_profile), std::move(superelevation_profile),
            std::move(grade_profile),
            lines::kSuperelevationReferenceBaselengthMeters,
            lines::kNodeSpacingMeters);
        (void)mismatched;
    } catch (const std::invalid_argument&) {
        refused_domain_mismatch = true;
    }
    Expect(refused_domain_mismatch,
           "three profiles that disagree on their station domain are refused");

    // The other side of that rule. Each family reaches the end of the line
    // through its own segment lengths, and the same total reached through a
    // different partition need not round to the same binary64 number. These two
    // partitions of 765.3 m differ in their last bits; refusing them would turn
    // a rule about covering the same line into a rule about how the line was
    // written down.
    const std::vector<double> first_partition{299.3, 140.7, 81.7, 243.6};
    const std::vector<double> second_partition{252.1, 410.2, 103.0};
    const auto level_profile = [](auto make, const std::vector<double>& lengths) {
        std::vector<TrackScalarSegment> segments;
        segments.reserve(lengths.size());
        for (const double length : lengths) {
            segments.push_back(lines::Constant(length, 0.0));
        }
        return make(0.0, segments, {});
    };
    const auto level_vertical_profile = [](const std::vector<double>& lengths) {
        std::vector<orvd::track_geometry::TrackVerticalSegment> segments;
        segments.reserve(lengths.size());
        for (const double length : lengths) {
            segments.push_back(lines::ConstantGrade(length, 0.0));
        }
        return TrackVerticalProfile(0.0, std::move(segments), {});
    };
    bool accepted_equivalent_partitions = true;
    try {
        const TrackGeometry line(
            level_profile(TrackScalarProfile::Curvature, first_partition),
            level_profile(TrackScalarProfile::Superelevation, second_partition),
            level_vertical_profile(first_partition),
            lines::kSuperelevationReferenceBaselengthMeters, lines::kNodeSpacingMeters);
        const double end = line.end_track_station_meters();
        (void)line.EvaluateTrackFrame(end);
    } catch (const std::invalid_argument&) {
        accepted_equivalent_partitions = false;
    }
    Expect(accepted_equivalent_partitions,
           "three families that cover the same line through different segment "
           "partitions are accepted, because the domain rule asks them to cover "
           "the same stretch and not to have been added up the same way");

    bool refused_excessive_total = false;
    try {
        const TrackGeometry line(
            level_profile(TrackScalarProfile::Curvature, {6000.0, 6000.0}),
            level_profile(TrackScalarProfile::Superelevation, {6000.0, 6000.0}),
            level_vertical_profile({6000.0, 6000.0}),
            lines::kSuperelevationReferenceBaselengthMeters, 0.01);
        (void)line;
    } catch (const std::invalid_argument&) {
        refused_excessive_total = true;
    }
    Expect(refused_excessive_total,
           "the node resource bound applies to the whole line rather than "
           "being reset independently for each profile stretch");
    bool accepted_fine_spacing = true;
    try {
        const TrackGeometry line(
            level_profile(TrackScalarProfile::Curvature, {100.0}),
            level_profile(TrackScalarProfile::Superelevation, {100.0}),
            level_vertical_profile({100.0}),
            lines::kSuperelevationReferenceBaselengthMeters,
            0.01);
        (void)line;
    } catch (const std::invalid_argument&) {
        accepted_fine_spacing = false;
    }
    Expect(accepted_fine_spacing,
           "a centimetre spacing over a hundred metres is still accepted, so "
           "the bound refuses the absurd rather than the merely fine");
}

void CheckSupportStarts() {
    const TrackGeometry line = lines::MakeCanonicalLine();
    Expect(line.first_curved_track_station_meters().has_value() &&
               NearExact(*line.first_curved_track_station_meters(), 50.0, 4.0),
           "the curvature begins to act where its first non-constant segment "
           "begins, which is what a start-up domain contract compares against");
    Expect(line.first_graded_track_station_meters().has_value() &&
               NearExact(*line.first_graded_track_station_meters(), 50.0, 4.0),
           "the grade reports the same kind of support start");

    const TrackGeometry flat = lines::MakeSeamLine();
    Expect(!flat.first_graded_track_station_meters().has_value(),
           "a line with no grade anywhere reports no grade support start at "
           "all, rather than a station that would compare as if it acted");
}

void CheckProfileInputRefusals() {
    bool refused_unknown_shape = false;
    try {
        TrackScalarSegment bad = lines::Constant(1.0, 0.0);
        bad.shape = static_cast<orvd::track_geometry::TrackScalarSegmentShape>(99);
        (void)TrackScalarProfile::Curvature(0.0, {bad}, {});
    } catch (const orvd::track_geometry::TrackGeometryValidationError& error) {
        using namespace orvd::track_geometry;
        refused_unknown_shape =
            error.location ==
                TrackGeometryLocation{TrackProfileKind::kCurvature,
                                      TrackGeometryPart::kSegment, 0,
                                      TrackGeometryField::kShape} &&
            std::string_view(error.what()).contains("unsupported segment shape");
    }
    Expect(refused_unknown_shape,
           "an unknown segment shape is refused rather than interpreted as a "
           "different polynomial family");

}

void CheckGravityDirection() {
    const Eigen::Vector3d gravity = GravitationalAccelerationInInertial(9.81);
    Expect(NearExact(gravity.x(), 0.0, 4.0) && NearExact(gravity.y(), 0.0, 4.0) &&
               NearExact(gravity.z(), 9.81, 4.0),
           "the inertial frame states gravity along its downward axis, so an "
           "assembler installs a positive vertical component");
    bool refused = false;
    try {
        (void)GravitationalAccelerationInInertial(-9.81);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    Expect(refused,
           "a negative magnitude is refused rather than quietly reversing the "
           "direction the frame has already fixed");
}

// Gate 3: the pitch of the track frame and the vertical rate of the centerline
// have to agree in magnitude, not merely in sign. A sign-only assertion passes
// for an implementation that is wrong by a factor of the tangent norm, which at
// a realistic grade is a relative error of order grade squared over two and
// therefore invisible.
void CheckGradeSignAndMagnitude() {
    for (const double grade : {0.30, -0.30, 0.02}) {
        const TrackGeometry line = lines::MakeSteepConstantLine(grade, 0.10);
        const double station = 150.0;
        const auto kinematics = line.EvaluateTrackFrame(station);
        const double longitudinal_vertical =
            kinematics.pose().rotation_inertial_from_track()(2, 0);
        const double expected = -grade / std::sqrt(1.0 + grade * grade);
        Expect(NearExact(longitudinal_vertical, expected, 8.0),
               "the vertical component of the track frame's longitudinal axis "
               "at grade " +
                   std::to_string(grade) +
                   " equals the negated grade over the tangent norm");
    }
}

void CheckSeamIdentityAndContinuityRefusals() {
    const auto refuses = [](auto&& build) {
        try {
            build();
        } catch (const std::invalid_argument&) {
            return true;
        } catch (...) {
            return false;
        }
        return false;
    };

    // A boundary where the declared values disagree and no window is declared
    // across it. The first station derivative of everything built on the
    // profile does not exist there, so the profile is refused rather than
    // silently answering with one side of it.
    Expect(refuses(
               [] {
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.5)},
                       {});
               }),
           "a boundary whose declared values disagree, with no seam window "
           "across it, is refused at construction");

    // The same two segments become legal once the transition is declared.
    bool accepted = true;
    try {
        TrackSeamTransition seam;
        seam.preceding_segment_index = 0;
        seam.window_length_meters = 4.0;
        (void)TrackScalarProfile::Curvature(
            0.0, {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.5)},
            {seam});
    } catch (const std::exception&) {
        accepted = false;
    }
    Expect(accepted,
           "declaring a seam window across that same boundary makes it legal, "
           "so the rule asks for a declaration rather than forbidding the shape");

    // A seam naming a segment with nothing after it has no boundary to sit on.
    Expect(refuses(
               [] {
                   TrackSeamTransition seam;
                   seam.preceding_segment_index = 1;
                   seam.window_length_meters = 2.0;
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.0)},
                       {seam});
               }),
           "a seam naming the last segment is refused, because there is no "
           "following segment to form a boundary with");

    Expect(refuses(
               [] {
                   TrackSeamTransition first;
                   first.preceding_segment_index = 0;
                   first.window_length_meters = 2.0;
                   TrackSeamTransition second;
                   second.preceding_segment_index = 0;
                   second.window_length_meters = 4.0;
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.0)},
                       {first, second});
               }),
           "two seams naming the same segment are refused");

    // A window wider than the segment beside it would need values from a
    // segment further along, which is not what a boundary transition means.
    Expect(refuses(
               [] {
                   TrackSeamTransition seam;
                   seam.preceding_segment_index = 0;
                   seam.window_length_meters = 30.0;
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.0)},
                       {seam});
               }),
           "a half window reaching past an adjacent segment is refused");

    // A non-positive window has no interior to smooth, and its width
    // is a divisor of the local coordinate.
    Expect(refuses(
               [] {
                   TrackSeamTransition seam;
                   seam.preceding_segment_index = 0;
                   seam.window_length_meters = 0.0;
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(10.0, 0.5)},
                       {seam});
               }),
           "a window of zero length is refused rather than used as a divisor");

    // Two windows on different boundaries, each legal on its own, whose spans
    // collide. The piecewise definition would then have no single answer on the
    // overlap.
    Expect(refuses(
               [] {
                   TrackSeamTransition first;
                   first.preceding_segment_index = 0;
                   first.window_length_meters = 8.0;
                   TrackSeamTransition second;
                   second.preceding_segment_index = 1;
                   second.window_length_meters = 8.0;
                   (void)TrackScalarProfile::Curvature(
                       0.0,
                       {lines::Constant(10.0, 0.0), lines::Constant(5.0, 0.5),
                        lines::Constant(10.0, 0.9)},
                       {first, second});
               }),
           "two windows on different boundaries whose spans collide are "
           "refused");

}

}  // namespace

int main() {
    CheckSeamIdentityAndContinuityRefusals();
    CheckCircularCurvatureOutsideSeamWindows();
    CheckCircularPositionAgainstClosedForm();
    CheckLeftHandCurveMirrorsTheRightHandOne();
    CheckPlanarUnitSpeedAndGradeDerivative();
    CheckCombinedPlanVerticalAndSuperelevationGeometry();
    CheckTrackFrameLongitudinalAxis();
    CheckTransitionIsHermiteCubic();
    CheckSeamCubicEntersTheCenterline();
    CheckSuperelevationSeam();
    CheckQuadratureConvergence();
    CheckDefinitionBoundsAndSuperelevationRefusals();
    CheckSupportStarts();
    CheckProfileInputRefusals();
    CheckGravityDirection();
    CheckGradeSignAndMagnitude();
    if (failure_count != 0) {
        std::printf("%d track geometry invariant checks failed\n",
                    failure_count);
        return 1;
    }
    std::printf("track geometry invariants verified\n");
    return 0;
}
