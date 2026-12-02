#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <vector>

#include "vehicle_project_preview_computation.h"
#include "vehicle_project_track_profile_stations.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

// A 1 mm envelope for the centreline and the laid rail surfaces, including the
// 0.1 mm reserved for simplifying the measured cross section.
constexpr double kTrackToleranceMeters = 0.001;
constexpr double kSectionToleranceMeters = kTrackToleranceMeters / 10;

// Keep the crown and the segments intersecting the measuring plane during simplification.
std::vector<std::array<double, 2>> DrawRailSection(const wheel_rail_contact::LaidRailProfile& rail,
                                                   double vertical_offset, double measuring_depth) {
    const auto point = [&](std::size_t i) -> Eigen::Vector2d {
        return {rail.rolled_lateral_meters[i], rail.rolled_vertical_meters[i]};
    };
    const auto last = rail.rolled_lateral_meters.size() - 1;
    const auto& z = rail.rolled_vertical_meters;
    const auto crown = std::ranges::min_element(z);
    const double level = *crown + measuring_depth;
    std::vector<std::size_t> anchors{0, static_cast<std::size_t>(crown - z.begin()), last};
    for (std::size_t i = 1; i <= last; ++i) {
        const auto [low, high] = std::minmax(z[i - 1], z[i]);
        if (low <= level && level <= high) {
            anchors.push_back(i - 1);
            anchors.push_back(i);
        }
    }
    std::ranges::sort(anchors);
    std::vector<std::array<double, 2>> drawing;
    const auto append = [&](std::size_t i) {
        drawing.push_back({rail.datum.lateral_datum_meters + rail.rolled_lateral_meters[i],
                           vertical_offset + rail.rolled_vertical_meters[i]});
    };
    const auto simplify = [&](auto& self, std::size_t first, std::size_t end) -> void {
        const Eigen::Vector2d start = point(first), chord = point(end) - start;
        const double length_squared = chord.squaredNorm();
        double largest = kSectionToleranceMeters * kSectionToleranceMeters;
        std::size_t split = end;
        for (std::size_t i = first + 1; i < end; ++i) {
            const Eigen::Vector2d offset = point(i) - start;
            const double t = length_squared == 0.0
                                 ? 0.0
                                 : std::clamp(offset.dot(chord) / length_squared, 0.0, 1.0);
            const double distance = (offset - t * chord).squaredNorm();
            if (distance > largest) {
                largest = distance;
                split = i;
            }
        }
        if (split != end) {
            self(self, first, split);
            self(self, split, end);
        } else {
            append(end);
        }
    };
    append(0);
    for (std::size_t i = 1; i < anchors.size(); ++i) {
        if (anchors[i - 1] < anchors[i])
            simplify(simplify, anchors[i - 1], anchors[i]);
    }
    return drawing;
}

// The inputs are sampled on a single smooth piece. Curvature, grade and superelevation are
// at most quintic there, except for circular vertical grade, which is monotone.
// At six equispaced nodes the quintic interpolation weights have an absolute
// sum below 4. Applying this to the residual from the endpoint line bounds the
// whole piece, including a seam whose extrema fall between the sample stations.
struct ProfileBounds {
    Eigen::Array3d low;
    Eigen::Array3d high;
};

ProfileBounds BoundProfiles(const track_geometry::TrackGeometry& line, double start, double end) {
    const auto values = [&](double s) -> Eigen::Array3d {
        return {line.CurvatureRadiansPerMeter(s), line.CenterlineUpwardGrade(s),
                line.SuperelevationMeters(s)};
    };
    const auto first = values(start), last = values(end);
    Eigen::Array3d residual = Eigen::Array3d::Zero();
    for (int i = 1; i < 5; ++i) {
        const double t = i / 5.0;
        residual =
            residual.max((values(std::lerp(start, end, t)) - first - t * (last - first)).abs());
    }
    return {first.min(last) - 4 * residual, first.max(last) + 4 * residual};
}

struct SweptSectionSize {
    double radius{};
    double longest_edge{};
};

double ChordErrorBound(const track_geometry::TrackGeometry& line, double start, double end,
                       const SweptSectionSize& section) {
    const auto [low, high] = BoundProfiles(line, start, end);
    const double h = end - start;
    const double turn = h * std::max(std::abs(low.x()), std::abs(high.x()));
    // The horizontal second derivative has magnitude |curvature|. For height,
    // the derivative lies in the grade range: its linear interpolation error
    // is at most h times the range of that derivative divided by four.
    const double center = std::hypot(h * turn / 8, h * (high.y() - low.y()) / 4);
    if (section.radius == 0.0)
        return center;

    const auto roll = [&](double superelevation) {
        return std::asin(std::clamp(
            superelevation / line.superelevation_reference_baselength_meters(), -1.0, 1.0));
    };
    const double tilt = std::atan(high.y()) - std::atan(low.y()) + roll(high.z()) - roll(low.z());
    // Heading differs from linear heading by h * range(curvature) / 4.
    // A unit vector under linear heading has chord error at most turn² / 8.
    // Pitch and roll can each move the vector by at most their angular range.
    const double rotation = turn * turn / 8 + h * (high.x() - low.x()) / 4 + tilt;
    // A swept face is drawn as two triangles. Its diagonal differs from bilinear
    // interpolation by at most a quarter of the edge's change under rotation.
    return center + section.radius * rotation +
           section.longest_edge * std::min(2.0, turn + tilt) / 4 + kSectionToleranceMeters;
}

}  // namespace

void DrawProjectTrack(const PreviewTrack& track, VehicleProjectPreview& preview) {
    SweptSectionSize section;
    if (track.profile_vertical_offset_meters) {
        for (const auto& rail : track.rails) {
            const auto& points = preview.swept_sections.emplace_back(
                DrawRailSection(rail, *track.profile_vertical_offset_meters,
                                track.record.cross_section.gauge_measuring_depth_meters));
            for (std::size_t i = 0; i < points.size(); ++i) {
                const auto [y, z] = points[i];
                section.radius = std::max(section.radius, std::hypot(y, z));
                if (i > 0)
                    section.longest_edge =
                        std::max(section.longest_edge,
                                 std::hypot(y - points[i - 1][0], z - points[i - 1][1]));
            }
        }
    }
    const auto& line = track.line;
    const double start = line.start_track_station_meters(), end = line.end_track_station_meters();
    std::vector<double> boundaries{start, end};
    const auto include = [&](double s) {
        if (s > start && s < end)
            boundaries.push_back(s);
    };
    const auto& geometry = track.record.geometry;
    VisitTrackProfileStations(geometry.curvature_profile, start, include);
    VisitTrackProfileStations(geometry.vertical_profile, start, include);
    VisitTrackProfileStations(geometry.superelevation_profile, start, include);
    std::ranges::sort(boundaries);
    boundaries.erase(std::unique(boundaries.begin(), boundaries.end()), boundaries.end());

    const auto sample = [&](auto& self, double from, double to) -> void {
        const double mid = std::midpoint(from, to);
        if (from < mid && mid < to &&
            ChordErrorBound(line, from, to, section) > kTrackToleranceMeters) {
            self(self, from, mid);
            self(self, mid, to);
        } else {
            preview.path_frames.push_back(line.EvaluateTrackFrame(to).pose());
        }
    };
    preview.path_frames.push_back(line.EvaluateTrackFrame(start).pose());
    for (std::size_t i = 1; i < boundaries.size(); ++i)
        sample(sample, boundaries[i - 1], boundaries[i]);
}

}  // namespace orvd::vehicle_project_editing::internal
