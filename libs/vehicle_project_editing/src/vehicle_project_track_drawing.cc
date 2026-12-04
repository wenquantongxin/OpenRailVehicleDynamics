#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

#include "orvd/forces/track_irregularity_on_line.h"
#include "orvd/wheel_rail_contact/wheel_rail_pose.h"
#include "vehicle_project_preview_computation.h"
#include "vehicle_project_track_profile_stations.h"
#include "wheel_rail_pose_constants.h"

namespace orvd::vehicle_project_editing::internal {
namespace {

// A 1 mm envelope for the centreline and the laid rail surfaces, including the
// 0.1 mm reserved for simplifying the measured cross section.
constexpr double kTrackToleranceMeters = 0.001;
constexpr double kSectionToleranceMeters = kTrackToleranceMeters / 10;

// Keep the crown and the segments intersecting the measuring plane during simplification.
template <class DrawingPoint>
std::vector<std::array<double, 2>> DrawRailSection(const wheel_rail_contact::LaidRailProfile& rail,
                                                   double measuring_depth,
                                                   DrawingPoint drawing_point) {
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
    const auto append = [&](std::size_t i) { drawing.push_back(drawing_point(i)); };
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

// The deviation of an interpolated swept face is maximal at a corner of its bounding rectangle.
struct SectionSample {
    double station;
    SectionFrameDrawing frame;
    std::array<Eigen::Vector3d, 4> corners;
};

double SweepError(const SectionSample& first, const SectionSample& middle,
                  const SectionSample& last) {
    const double t = (middle.station - first.station) / (last.station - first.station);
    double error = 0;
    for (std::size_t i = 0; i < middle.corners.size(); ++i)
        error = std::max(error, (middle.corners[i] -
                                 (first.corners[i] + t * (last.corners[i] - first.corners[i])))
                                    .norm());
    return error;
}

std::vector<SectionFrameDrawing> DrawDisplacedSection(
    const PreviewTrack& track, wheel_rail_contact::WheelSide side,
    const wheel_rail_contact::RailGaugeDatum& datum,
    const std::vector<std::array<double, 2>>& profile, const std::vector<double>& stations,
    std::array<SectionFrameDrawing, 2>& nominal_ends) {
    const auto nominal = configuration::internal::MakePoseConstants(
        datum, side, track.contact->rail_profile_vertical_datum.offset_meters,
        track.contact->definition.wheel);
    const auto ys = std::ranges::minmax(profile, {}, [](const auto& p) { return p[0]; });
    const auto zs = std::ranges::minmax(profile, {}, [](const auto& p) { return p[1]; });
    const auto section_frame = [&](double station,
                                   const wheel_rail_contact::TrackIrregularityField* field) {
        const auto base = track.line.EvaluateTrackFrame(station).pose();
        const auto placed = wheel_rail_contact::PlaceRailSectionAtStation(nominal, side, field, station);
        const auto& rotation = base.rotation_inertial_from_track();
        return SectionFrameDrawing{
            base.origin_in_inertial_meters() + rotation * placed.OffsetInTrack(),
            placed.RotationIn(rotation)};
    };
    nominal_ends = {section_frame(track.line.start_track_station_meters(), nullptr),
                    section_frame(track.line.end_track_station_meters(), nullptr)};
    const auto at = [&](double station) {
        const auto* field = forces::IrregularityOnLineAt(track.line, track.irregularity, station);
        SectionSample sample{station, section_frame(station, field), {}};
        std::size_t i = 0;
        for (double y : {ys.min[0], ys.max[0]})
            for (double z : {zs.min[1], zs.max[1]})
                sample.corners[i++] =
                    sample.frame.origin + sample.frame.rotation * Eigen::Vector3d(0, y, z);
        return sample;
    };
    // Refine the actual swept corners between the tolerance-selected stations.
    constexpr double allowance = (kTrackToleranceMeters - kSectionToleranceMeters) / 3;
    std::vector<SectionSample> samples{at(stations.front())};
    const auto refine = [&](auto& self, const SectionSample& a, const SectionSample& b) -> void {
        const auto mid = std::midpoint(a.station, b.station);
        if (mid > a.station && mid < b.station) {
            const auto middle = at(mid);
            if (SweepError(a, middle, b) > allowance ||
                SweepError(a, at(std::midpoint(a.station, mid)), b) > allowance ||
                SweepError(a, at(std::midpoint(mid, b.station)), b) > allowance) {
                self(self, a, middle);
                self(self, middle, b);
                return;
            }
        }
        samples.push_back(b);
    };
    for (std::size_t i = 1; i < stations.size(); ++i) {
        const auto previous = samples.back();
        refine(refine, previous, at(stations[i]));
    }
    std::vector<SectionFrameDrawing> displayed{samples.front().frame};
    const auto reduce = [&](auto& self, std::size_t from, std::size_t to) -> void {
        double largest = allowance;
        std::size_t split = to;
        for (std::size_t i = from + 1; i < to; ++i) {
            const auto error = SweepError(samples[from], samples[i], samples[to]);
            if (error > largest) {
                largest = error;
                split = i;
            }
        }
        if (split == to)
            displayed.push_back(samples[to].frame);
        else {
            self(self, from, split);
            self(self, split, to);
        }
    };
    reduce(reduce, 0, samples.size() - 1);
    return displayed;
}
struct DerivativeBounds {
    double first, second, third;
};
DerivativeBounds BoundsOf(const wheel_rail_contact::NaturalCubicSpline::SegmentPolynomial& c) {
    const double inverse_spacing_squared = c.inverse_spacing * c.inverse_spacing;
    const double second = 2.0 * c.quadratic;
    const double third = 6.0 * c.cubic;
    // The quadratic first derivative lies inside the hull of its three Bernstein coefficients.
    const double first = std::max({std::abs(c.linear), std::abs(c.linear + c.quadratic),
                                   std::abs(c.linear + second + 3 * c.cubic)});
    return {first * c.inverse_spacing,
            std::max(std::abs(second), std::abs(second + third)) * inverse_spacing_squared,
            std::abs(third) * inverse_spacing_squared * c.inverse_spacing};
}

// A chord of length h on a scalar curve has error at most h² max|f''|/8.
// Accumulate adjacent spline segments until that bound requires a rail section. Displacement
// moves the rail origin; roll and the two slope angles also move its profile corners.
void AddFieldStations(const wheel_rail_contact::NaturalCubicSpline& spline,
                      configuration::IrregularityComponent channel, double first, double last,
                      double arm, double roll_arm, const auto& insert) {
    using enum configuration::IrregularityComponent;
    const double amplitude = channel == kRoll ? roll_arm : (channel == kGauge ? 0.5 : 1.0);
    const double slope_arm = channel == kRoll ? 0.0 : (channel == kGauge ? 0.5 * arm : arm);
    constexpr double tolerance = (kTrackToleranceMeters - kSectionToleranceMeters) /
                                 (3 * configuration::kIrregularityChannels.size());
    const auto exceeds = [](double curvature, double length) {
        return curvature * length * length > 8 * tolerance;
    };
    double anchor = first, largest = 0;
    const auto last_segment = spline.segment_at(last);
    for (std::size_t i = spline.segment_at(first); i <= last_segment; ++i) {
        const double a = std::max(first, spline.knot(i)), b = std::min(last, spline.knot(i + 1));
        if (a >= b)
            continue;
        const auto d = BoundsOf(spline.polynomial(i));
        const double curvature =
            amplitude * (d.second + (channel == kRoll ? d.first * d.first : 0.0)) +
            slope_arm * (d.third + d.second * d.second);
        largest = std::max(largest, curvature);
        if (!exceeds(largest, b - anchor))
            continue;
        if (anchor < a)
            insert(a);
        anchor = a;
        largest = curvature;
        const auto split = [&](auto& self, double left, double right) -> void {
            const double mid = std::midpoint(left, right);
            if (left < mid && mid < right && exceeds(curvature, right - left)) {
                self(self, left, mid);
                insert(mid);
                anchor = mid;
                self(self, mid, right);
            }
        };
        split(split, a, b);
    }
}

}  // namespace

void DrawProjectTrack(const PreviewTrack& track, double first, double last,
                      VehicleProjectPreview& preview) {
    SweptSectionSize section;
    if (track.contact) {
        for (std::size_t index = 0; index < track.rails.size(); ++index) {
            const auto& rail = track.rails[index];
            std::optional<wheel_rail_contact::SideResolvedProfile> raw;
            if (track.irregularity)
                raw = track.record.cross_section.rail_profile.ResolveForSide(
                    index == 0 ? wheel_rail_contact::WheelSide::kLeft
                               : wheel_rail_contact::WheelSide::kRight);
            const auto& points = preview.swept_sections.emplace_back(DrawRailSection(
                rail, track.record.cross_section.gauge_measuring_depth_meters, [&](std::size_t i) {
                    if (raw)
                        return std::array{raw->lateral_meters()[i], raw->vertical_meters()[i]};
                    return std::array{
                        rail.datum.lateral_datum_meters + rail.rolled_lateral_meters[i],
                        track.contact->rail_profile_vertical_datum.offset_meters +
                            rail.rolled_vertical_meters[i]};
                }));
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

    std::vector<double> section_stations{first, start};
    const auto sample = [&](auto& self, double from, double to) -> void {
        const double mid = std::midpoint(from, to);
        if (from < mid && mid < to &&
            ChordErrorBound(line, from, to, section) > kTrackToleranceMeters) {
            self(self, from, mid);
            self(self, mid, to);
        } else {
            preview.path_frames.push_back(line.EvaluateTrackFrame(to).pose());
            if (track.irregularity)
                section_stations.push_back(to);
        }
    };
    preview.path_frames.push_back(line.EvaluateTrackFrame(start).pose());
    for (std::size_t i = 1; i < boundaries.size(); ++i)
        sample(sample, boundaries[i - 1], boundaries[i]);
    if (!track.irregularity || preview.swept_sections.empty())
        return;
    section_stations.push_back(last);
    const auto insert = [&](double s) {
        if (s > first && s < last)
            section_stations.push_back(s);
    };
    insert(std::nextafter(start, -std::numeric_limits<double>::infinity()));
    insert(std::nextafter(end, std::numeric_limits<double>::infinity()));
    double roll_arm = 0;
    for (const auto& rail : track.rails)
        roll_arm = std::max(roll_arm,
                            std::hypot(rail.datum.lateral_datum_meters,
                                       track.contact->rail_profile_vertical_datum.offset_meters) +
                                section.radius);
    const auto splines = track.irregularity->splines();
    for (const auto& channel : configuration::kIrregularityChannels) {
        const auto* spline = splines.*channel.spline;
        if (!spline)
            continue;
        const double a = std::max(start, spline->knot(0));
        const double b = std::min(end, spline->knot(spline->size() - 1));
        if (a > b)
            continue;
        insert(a);
        insert(b);
        insert(std::nextafter(a, -std::numeric_limits<double>::infinity()));
        insert(std::nextafter(b, std::numeric_limits<double>::infinity()));
        AddFieldStations(*spline, channel.component, a, b, section.radius, roll_arm, insert);
    }
    std::ranges::sort(section_stations);
    section_stations.erase(std::unique(section_stations.begin(), section_stations.end()),
                           section_stations.end());
    for (std::size_t i = 0; i < track.rails.size(); ++i) {
        const auto side =
            i == 0 ? wheel_rail_contact::WheelSide::kLeft : wheel_rail_contact::WheelSide::kRight;
        preview.section_frames.push_back(DrawDisplacedSection(
            track, side, track.rails[i].datum, preview.swept_sections[i], section_stations,
            preview.nominal_section_ends.emplace_back()));
    }
}

}  // namespace orvd::vehicle_project_editing::internal
