#include "orvd/configuration/track_geometry_record.h"

#include <utility>
#include <variant>

namespace orvd::configuration {
namespace {

track_geometry::TrackScalarSegment ToKernelSegment(const ConstantScalarSegment& segment) {
    return {segment.length_meters, track_geometry::TrackScalarSegmentShape::kConstant,
            segment.value, segment.value};
}

track_geometry::TrackScalarSegment ToKernelSegment(const HermiteCubicBlendSegment& segment) {
    return {segment.length_meters, track_geometry::TrackScalarSegmentShape::kHermiteCubicBlend,
            segment.start_value, segment.end_value};
}

track_geometry::TrackScalarProfile BuildScalarProfile(
    const TrackProfileRecord<TrackScalarSegmentRecord>& profile, double start,
    track_geometry::TrackProfileKind kind) {
    std::vector<track_geometry::TrackScalarSegment> segments;
    segments.reserve(profile.segments.size());
    for (const auto& segment : profile.segments) {
        segments.push_back(
            std::visit([](const auto& value) { return ToKernelSegment(value); }, segment));
    }
    return {start, std::move(segments), profile.seam_transitions, kind};
}

}  // namespace

track_geometry::TrackGeometry BuildTrackGeometry(const TrackGeometryRecord& record) {
    using Kind = track_geometry::TrackProfileKind;
    const double start = record.start_track_station_meters;
    auto curvature = BuildScalarProfile(record.curvature_profile, start, Kind::kCurvature);
    auto superelevation =
        BuildScalarProfile(record.superelevation_profile, start, Kind::kSuperelevation);
    const auto& vertical = record.vertical_profile;
    return {std::move(curvature),
            std::move(superelevation),
            {start, vertical.segments, vertical.seam_transitions},
            record.superelevation_reference_baselength_meters,
            record.station_node_spacing_meters};
}

}  // namespace orvd::configuration
