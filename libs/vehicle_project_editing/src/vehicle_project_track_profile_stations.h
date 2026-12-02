#pragma once

#include <numeric>
#include <variant>
#include <vector>

namespace orvd::vehicle_project_editing::internal {

inline double TrackSegmentLength(const auto& segment) {
    return std::visit([](const auto& value) { return value.length_meters; }, segment);
}

// Include short segments and both boundaries of every quintic window at any drawing scale.
void VisitTrackProfileStations(const auto& profile, double start, auto include) {
    std::vector<double> ends;
    double station = start;
    include(station);
    for (const auto& segment : profile.segments) {
        const double end = station + TrackSegmentLength(segment);
        include(std::midpoint(station, end));
        include(end);
        ends.push_back(end);
        station = end;
    }
    for (const auto& seam : profile.seam_transitions) {
        const double center = ends[seam.preceding_segment_index];
        include(center - seam.window_length_meters / 2);
        include(center + seam.window_length_meters / 2);
    }
}

}  // namespace orvd::vehicle_project_editing::internal
