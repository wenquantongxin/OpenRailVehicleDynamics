#include "orvd/configuration/track_geometry_record.h"

#include <variant>
#include <vector>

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

std::vector<track_geometry::TrackScalarSegment> ToKernelSegments(
    const TrackProfileRecord<TrackScalarSegmentRecord>& profile) {
    std::vector<track_geometry::TrackScalarSegment> segments;
    segments.reserve(profile.segments.size());
    for (const auto& segment : profile.segments) {
        segments.push_back(
            std::visit([](const auto& value) { return ToKernelSegment(value); }, segment));
    }
    return segments;
}

}  // namespace

track_geometry::TrackGeometry BuildTrackGeometry(const TrackGeometryRecord& record) {
    using track_geometry::TrackScalarProfile;
    const double start = record.start_track_station_meters;
    const auto& curvature = record.curvature_profile;
    const auto& superelevation = record.superelevation_profile;
    const auto& vertical = record.vertical_profile;
    return {TrackScalarProfile::Curvature(start, ToKernelSegments(curvature),
                                          curvature.seam_transitions),
            TrackScalarProfile::Superelevation(start, ToKernelSegments(superelevation),
                                               superelevation.seam_transitions),
            {start, vertical.segments, vertical.seam_transitions},
            record.superelevation_reference_baselength_meters,
            record.station_node_spacing_meters};
}

}  // namespace orvd::configuration
