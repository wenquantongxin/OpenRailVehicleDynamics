#pragma once

#include <variant>
#include <vector>

#include "orvd/track_geometry/track_geometry.h"

namespace orvd::configuration {

struct ConstantScalarSegment {
    double length_meters{};
    double value{};
    bool operator==(const ConstantScalarSegment&) const = default;
};

struct HermiteCubicBlendSegment {
    double length_meters{};
    double start_value{};
    double end_value{};
    bool operator==(const HermiteCubicBlendSegment&) const = default;
};

using TrackScalarSegmentRecord = std::variant<ConstantScalarSegment, HermiteCubicBlendSegment>;

template <class Segment>
struct TrackProfileRecord {
    std::vector<Segment> segments;
    std::vector<track_geometry::TrackSeamTransition> seam_transitions;
    bool operator==(const TrackProfileRecord&) const = default;
};

struct TrackGeometryRecord {
    double start_track_station_meters{};
    double station_node_spacing_meters{};
    double superelevation_reference_baselength_meters{};
    TrackProfileRecord<TrackScalarSegmentRecord> curvature_profile;
    TrackProfileRecord<TrackScalarSegmentRecord> superelevation_profile;
    TrackProfileRecord<track_geometry::TrackVerticalSegment> vertical_profile;
    bool operator==(const TrackGeometryRecord&) const = default;
};

// Compiles the declared profiles in order and applies the line's domain rules.
[[nodiscard]] track_geometry::TrackGeometry BuildTrackGeometry(const TrackGeometryRecord& record);

}  // namespace orvd::configuration
