#pragma once

#include <vector>

#include "orvd/track_geometry/track_geometry.h"

// Lines the gates are evaluated on.
//
// Every gate that talks about an orientation or a derivative needs curvature,
// superelevation, grade and heading to be non-zero at the same station. With
// any one of them zero the corresponding assertion collapses into an identity:
// at zero heading the two possible construction orders of the track frame
// commute, at zero grade the tangent is already horizontal so normalising it
// changes nothing, and at zero superelevation the roll is the identity. The
// canonical line therefore carries all four at once.

namespace orvd::track_geometry::test_lines {

inline constexpr double kCanonicalRadiusMeters = 300.0;
inline constexpr double kCanonicalSuperelevationMeters = 0.12;
inline constexpr double kCanonicalGrade = 0.02;
inline constexpr double kSuperelevationReferenceBaselengthMeters = 1.5;
inline constexpr double kNodeSpacingMeters = 0.5;

inline constexpr double kCanonicalStraightLengthMeters = 50.0;
inline constexpr double kCanonicalTransitionLengthMeters = 50.0;
inline constexpr double kCanonicalCircularLengthMeters = 200.0;
// Stations of the canonical curvature layout.
inline constexpr double kCanonicalTransitionStartMeters = 50.0;
inline constexpr double kCanonicalCircularStartMeters = 100.0;
inline constexpr double kCanonicalCircularEndMeters = 300.0;

inline TrackScalarSegment Constant(double length_meters, double value) {
    TrackScalarSegment segment;
    segment.length_meters = length_meters;
    segment.shape = TrackScalarSegmentShape::kConstant;
    segment.start_value = value;
    segment.end_value = value;
    return segment;
}

inline TrackScalarSegment Blend(double length_meters, double start_value,
                                double end_value) {
    TrackScalarSegment segment;
    segment.length_meters = length_meters;
    segment.shape = TrackScalarSegmentShape::kHermiteCubicBlend;
    segment.start_value = start_value;
    segment.end_value = end_value;
    return segment;
}

inline ConstantGradeSegment ConstantGrade(double length_meters,
                                           double grade) {
    return ConstantGradeSegment{length_meters, grade};
}

inline ParabolicVerticalCurveSegment ParabolicGrade(double length_meters,
                                                     double start_grade,
                                                     double end_grade) {
    return ParabolicVerticalCurveSegment{length_meters, start_grade,
                                         end_grade};
}

// Straight, transition, circular, transition, straight; superelevation and
// grade ramp in over the first transition and stay on. Right-hand curve, so the
// curvature is positive.
inline TrackGeometry MakeCanonicalLine() {
    const double curvature = 1.0 / kCanonicalRadiusMeters;
    auto curvature_profile = TrackScalarProfile::Curvature(
        0.0,
        {Constant(kCanonicalStraightLengthMeters, 0.0),
         Blend(kCanonicalTransitionLengthMeters, 0.0, curvature),
         Constant(kCanonicalCircularLengthMeters, curvature),
         Blend(kCanonicalTransitionLengthMeters, curvature, 0.0),
         Constant(kCanonicalStraightLengthMeters, 0.0)},
        {});
    auto superelevation_profile = TrackScalarProfile::Superelevation(
        0.0,
        {Constant(kCanonicalStraightLengthMeters, 0.0),
         Blend(kCanonicalTransitionLengthMeters, 0.0,
               kCanonicalSuperelevationMeters),
         Constant(kCanonicalCircularLengthMeters,
                  kCanonicalSuperelevationMeters),
         Blend(kCanonicalTransitionLengthMeters, kCanonicalSuperelevationMeters,
               0.0),
         Constant(kCanonicalStraightLengthMeters, 0.0)},
        {});
    TrackVerticalProfile grade_profile(
        0.0,
        {ConstantGrade(kCanonicalStraightLengthMeters, 0.0),
         ParabolicGrade(kCanonicalTransitionLengthMeters, 0.0,
                        kCanonicalGrade),
         ConstantGrade(300.0, kCanonicalGrade)},
        {});
    return TrackGeometry(std::move(curvature_profile),
                         std::move(superelevation_profile),
                         std::move(grade_profile),
                         kSuperelevationReferenceBaselengthMeters,
                         kNodeSpacingMeters);
}

// Everything constant and everything large: the grade is exaggerated so that a
// wrong pitch sign or a missing normalisation shows up as a first-order error
// rather than as something of order grade squared over two.
inline TrackGeometry MakeSteepConstantLine(double grade,
                                           double superelevation_meters) {
    const double curvature = 1.0 / kCanonicalRadiusMeters;
    auto curvature_profile = TrackScalarProfile::Curvature(
        0.0, {Constant(300.0, curvature)}, {});
    auto superelevation_profile = TrackScalarProfile::Superelevation(
        0.0, {Constant(300.0, superelevation_meters)}, {});
    TrackVerticalProfile grade_profile(
        0.0, {ConstantGrade(300.0, grade)}, {});
    return TrackGeometry(std::move(curvature_profile),
                         std::move(superelevation_profile),
                         std::move(grade_profile),
                         kSuperelevationReferenceBaselengthMeters,
                         kNodeSpacingMeters);
}

// A level straight stretch of stated length and node spacing. Used to put a
// projection root where a scan over interior nodes cannot see it: in the first
// or last half interval, exactly between two nodes, or on a line short enough
// that the grid has no interior node at all.
inline TrackGeometry MakeLevelStraightLine(double length_meters,
                                           double node_spacing_meters) {
    return TrackGeometry(
        TrackScalarProfile::Curvature(0.0, {Constant(length_meters, 0.0)}, {}),
        TrackScalarProfile::Superelevation(0.0, {Constant(length_meters, 0.0)}, {}),
        TrackVerticalProfile(0.0, {ConstantGrade(length_meters, 0.0)}, {}),
        kSuperelevationReferenceBaselengthMeters, node_spacing_meters);
}

// A level circular line for projection checks in which grade and
// superelevation cannot mask the planar distance Hessian.
inline TrackGeometry MakeLevelCircularLine(double radius_meters,
                                           double length_meters,
                                           double node_spacing_meters) {
    const double curvature = 1.0 / radius_meters;
    return TrackGeometry(
        TrackScalarProfile::Curvature(0.0, {Constant(length_meters, curvature)}, {}),
        TrackScalarProfile::Superelevation(0.0, {Constant(length_meters, 0.0)}, {}),
        TrackVerticalProfile(0.0, {ConstantGrade(length_meters, 0.0)}, {}),
        kSuperelevationReferenceBaselengthMeters, node_spacing_meters);
}

// A straight stretch meeting a circular one with a declared seam window across
// the boundary. Outside the window the circular curvature is exactly the
// reciprocal of the radius; inside it the cubic runs.
inline constexpr double kSeamBoundaryMeters = 100.0;
inline constexpr double kSeamWindowLengthMeters = 6.0;

inline TrackGeometry MakeSeamLine() {
    const double curvature = 1.0 / kCanonicalRadiusMeters;
    TrackSeamTransition seam;
    seam.preceding_segment_index = 0;
    seam.window_length_meters = kSeamWindowLengthMeters;
    auto curvature_profile = TrackScalarProfile::Curvature(
        0.0,
        {Constant(kSeamBoundaryMeters, 0.0), Constant(200.0, curvature)},
        {seam});
    auto superelevation_profile = TrackScalarProfile::Superelevation(
        0.0, {Constant(300.0, 0.0)}, {});
    TrackVerticalProfile grade_profile(
        0.0, {ConstantGrade(300.0, 0.0)}, {});
    return TrackGeometry(std::move(curvature_profile),
                         std::move(superelevation_profile),
                         std::move(grade_profile),
                         kSuperelevationReferenceBaselengthMeters,
                         kNodeSpacingMeters);
}

// A line that is straight in plan and rises then falls, producing two local
// projection minima for a point below its apex.
inline constexpr double kArchLengthMeters = 10.0;
inline constexpr double kArchGrade = 1.0;

inline TrackGeometry MakeSymmetricGradeArchLine(double node_spacing_meters) {
    return TrackGeometry(
        TrackScalarProfile::Curvature(0.0, {Constant(kArchLengthMeters, 0.0)}, {}),
        TrackScalarProfile::Superelevation(0.0, {Constant(kArchLengthMeters, 0.0)}, {}),
        TrackVerticalProfile(
            0.0,
            {ParabolicGrade(0.5 * kArchLengthMeters, kArchGrade, 0.0),
             ParabolicGrade(0.5 * kArchLengthMeters, 0.0, -kArchGrade)},
            {}),
        kSuperelevationReferenceBaselengthMeters, node_spacing_meters);
}

}  // namespace orvd::track_geometry::test_lines
