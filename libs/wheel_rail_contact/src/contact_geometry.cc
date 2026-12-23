#include "orvd/wheel_rail_contact/contact_geometry.h"

#include "profile_geometry_internal.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace orvd::wheel_rail_contact {
namespace {

NaturalCubicSpline RailSurface(const ProfilePoints& rail, WheelSide side, double step) {
    const auto nodes = WheelProfilePreprocessing({step}).LayRailControlNodes(rail, side);
    return {nodes.lateral_meters, nodes.vertical_meters};
}

// Project the wheel surface of revolution along the rail. The visible point
// on each circle has a normal perpendicular to the rail's longitudinal axis.
struct Projection {
    double radius, roll, cr, sr, cy, sy, tan_yaw, lateral, vertical;

    Projection(const ContactPoseScalars& pose, double nominal_radius)
        : radius(nominal_radius),
          roll(pose.roll_radians), cr(std::cos(roll)), sr(std::sin(roll)),
          cy(std::cos(pose.yaw_radians)), sy(std::sin(pose.yaw_radians)), tan_yaw(sy / cy),
          lateral(cr * pose.lateral_offset_meters + sr * pose.vertical_raise_meters),
          vertical(sr * pose.lateral_offset_meters - cr * pose.vertical_raise_meters) {}

    std::array<double, 2> Project(double station, double height, double slope) const {
        const double sine = std::clamp(-tan_yaw * slope, -1.0, 1.0);
        const double r = radius + height;
        const double y = sy * sine * r + cy * station;
        const double z = r * std::sqrt(1.0 - sine * sine) - radius;
        return {lateral + (cr * y - sr * z), vertical + (sr * y + cr * z)};
    }

    struct Section {
        double station, height, sine;
    };

    // Undo the roll, then locate the circle that presents the common normal.
    Section SectionAt(double y, double z, double normal_angle) const {
        const double dy = y - lateral;
        const double dz = z - vertical;
        const double ordinate = cr * dy + sr * dz;
        const double height = radius - sr * dy + cr * dz;
        const double sine = -tan_yaw * std::tan(normal_angle);
        return {(ordinate - sy * sine * height) / cy, height, sine};
    }
};

using Point = std::array<double, 2>;

void SmoothOutline(std::span<Point> points) {
    // Cubic B-spline knot values in the projected section. Smoothing a
    // meridian before projection changes the silhouette at nonzero yaw.
    Point previous = points.front();
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const Point current = points[i];
        for (int j = 0; j < 2; ++j) {
            points[i][j] = (previous[j] + 4 * current[j] + points[i + 1][j]) / 6;
        }
        previous = current;
    }
}

std::size_t MakeEnvelope(std::span<Point> points, double bin_width,
                         std::span<double> y, std::span<double> z) {
    if (!std::is_sorted(points.begin(), points.end())) {
        std::sort(points.begin(), points.end());
    }
    // A folded outline can have competing branches. Keep the outermost
    // material in each lateral bin, at its own coordinates.
    std::size_t count = 0;
    double previous_bin = -1;
    for (const auto& [lateral, vertical] : points) {
        const double bin = std::floor((lateral - points.front()[0]) / bin_width);
        if (bin != previous_bin) {
            ++count;
            previous_bin = bin;
        } else if (vertical <= z[count - 1]) {
            continue;
        }
        y[count - 1] = lateral;
        z[count - 1] = vertical;
    }
    return count;
}

// One polynomial on a known segment. The sweep advances the wheel and rail
// cursors together, so evaluating the surfaces needs no knot searches.
struct Segment {
    double origin;
    const NaturalCubicSpline::SegmentPolynomial& p;

    Segment(const NaturalCubicSpline& surface, std::size_t i)
        : origin(surface.knot(i)), p(surface.polynomial(i)) {}

    double Value(double y) const {
        const double u = (y - origin) * p.inverse_spacing;
        return ((p.cubic * u + p.quadratic) * u + p.linear) * u + p.constant;
    }

    double Slope(double y) const {
        const double u = (y - origin) * p.inverse_spacing;
        return ((3 * p.cubic * u + 2 * p.quadratic) * u + p.linear) * p.inverse_spacing;
    }
};

struct Overlap {
    double left{}, deepest{}, penetration{}, width{}, area{}, lateral_moment{}, vertical_moment{};

    void Integrate(const Segment& wheel, const Segment& rail, double a, double b) {
        const double center = std::midpoint(a, b);
        const double scale = (b - a) / 2;
        width += (b - a) * std::hypot(1.0, rail.Slope(center));

        // Four-point Gauss-Legendre integrates the area and both first
        // moments exactly. The vertical moment contains squared cubics.
        const auto pair = [&](double node, double weight) {
            for (const double y : {center - scale * node, center + scale * node}) {
                const double top = wheel.Value(y);
                const double bottom = rail.Value(y);
                const double da = weight * scale * (top - bottom);
                area += da;
                lateral_moment += y * da;
                vertical_moment += (top + bottom) * 0.5 * da;
            }
        };
        pair(0.3399810435848563, 0.6521451548625461);
        pair(0.8611363115940526, 0.3478548451374539);
    }
};

double Edge(double a, double b, double ga, double gb, auto gap) {
    if (ga == 0) return a;
    if (gb == 0) return b;
    for (;;) {
        const double mid = std::midpoint(a, b);
        if (mid == a || mid == b) return mid;
        const double g = gap(mid);
        if (g == 0) return mid;
        if ((g > 0) == (ga > 0)) a = mid;
        else b = mid;
    }
}

// Between successive knots of either surface the gap is cubic. Its extrema
// bound monotone pieces, including a whole contact between two clear knots.
void FindOverlaps(const NaturalCubicSpline& wheel, const NaturalCubicSpline& rail, auto emit) {
    double a = std::max(wheel.knot(0), rail.knot(0));
    const double end = std::min(wheel.knot(wheel.size() - 1), rail.knot(rail.size() - 1));
    if (a >= end) return;
    auto i = wheel.segment_at(a);
    auto j = rail.segment_at(a);
    Overlap overlap{.left = a};
    double ga = wheel.Evaluate(a) - rail.Evaluate(a);
    double slope = wheel.EvaluateFirstDerivative(a) - rail.EvaluateFirstDerivative(a);
    if (ga > 0) {
        overlap.penetration = ga;
        overlap.deepest = a;
    }
    while (a < end) {
        const Segment w(wheel, i), r(rail, j);
        const double b = std::min(wheel.knot(i + 1), rail.knot(j + 1));
        const auto gap = [&](double y) { return w.Value(y) - r.Value(y); };
        const double gb = gap(b);
        const double next_slope = w.Slope(b) - r.Slope(b);
        const double h = b - a;
        const double u = h * slope, v = h * next_slope;
        // The four Bernstein coefficients bound the gap over the interval.
        if (ga > 0 || gb > 0 || 3 * ga + u > 0 || 3 * gb - v > 0) {
            double part = a, previous = a, g = ga;
            const auto visit = [&](double y, double value) {
                if (value > overlap.penetration) {
                    overlap.penetration = value;
                    overlap.deepest = y;
                }
                if (g <= 0 && value > 0) {
                    part = overlap.left = Edge(previous, y, g, value, gap);
                } else if (g > 0 && value <= 0) {
                    const double right = Edge(previous, y, g, value, gap);
                    overlap.Integrate(w, r, part, right);
                    if (overlap.area > 0) emit(overlap, right);
                    overlap = {};
                }
                previous = y;
                g = value;
            };
            const double rise = gb - ga;
            internal::ForEachExtremum(u + v - 2 * rise, 3 * rise - 2 * u - v, u,
                                      [&](double t) {
                                          const double y = a + t * h;
                                          visit(y, gap(y));
                                      });
            visit(b, gb);
            if (gb > 0) overlap.Integrate(w, r, part, b);
        }
        if (b == wheel.knot(i + 1)) ++i;
        if (b == rail.knot(j + 1)) ++j;
        a = b;
        ga = gb;
        slope = next_slope;
    }
    if (overlap.area > 0) emit(overlap, end);
}

double Curvature(const NaturalCubicSpline& surface, double y) {
    const double slope = surface.EvaluateFirstDerivative(y);
    return surface.EvaluateSecondDerivative(y) / std::pow(1.0 + slope * slope, 1.5);
}

ContactPatch MakePatch(const Overlap& overlap, double right, const Projection& pose,
                       const NaturalCubicSpline& envelope, const NaturalCubicSpline& wheel,
                       const NaturalCubicSpline& rail, double cant) {
    ContactPatch patch;
    const double y = overlap.lateral_moment / overlap.area;
    const double angle = std::atan(rail.EvaluateFirstDerivative(y));
    const double delta = angle - pose.roll;
    const auto section = pose.SectionAt(y, envelope.Evaluate(y), delta);
    const double radius = section.height / std::sqrt(1 - section.sine * section.sine);
    const double x = -pose.sy * std::tan(delta) * radius;
    patch.centroid_lateral_meters = y;
    patch.centroid_vertical_meters = overlap.vertical_moment / overlap.area;
    patch.rail_profile_slope_angle_radians = angle;
    patch.rail_slope_angle_radians = angle + cant;
    patch.common_normal_angle_radians = delta;
    patch.wheel_station_meters = section.station;
    patch.wheel_longitudinal_meters = x;
    patch.rolling_radius_meters = radius;
    patch.wheel_curvature_per_meter = Curvature(wheel, section.station);
    patch.rail_curvature_per_meter = Curvature(rail, y);
    patch.rail_reference_longitudinal_meters =
        pose.cy * x - pose.sy * (pose.cr * section.station - pose.sr * (radius - pose.radius));
    patch.rail_reference_lateral_meters = y;
    patch.rail_reference_vertical_meters = rail.Evaluate(y);

    // Estimate the longitudinal chord using the rolling radius at maximum
    // overlap. This station can differ from the one at the lateral coordinate
    // of the section centroid.
    const double deepest = overlap.deepest;
    const double slope = rail.EvaluateFirstDerivative(deepest);
    const auto deepest_section =
        pose.SectionAt(deepest, envelope.Evaluate(deepest), std::atan(slope) - pose.roll);
    const double local_radius = pose.radius + wheel.Evaluate(deepest_section.station);
    const double depth = overlap.penetration / (pose.cr + pose.sr * slope);
    const double normal = overlap.penetration / std::hypot(1.0, slope);
    patch.longitudinal_length_meters = 2 * std::sqrt(2 * local_radius * depth - normal * normal);
    patch.vertical_penetration_meters = overlap.penetration;
    patch.normal_penetration_meters = normal;
    patch.chord_width_meters = right - overlap.left;
    patch.arc_width_meters = overlap.width;
    patch.cross_section_area_square_meters = overlap.area;
    return patch;
}

}  // namespace

ContactGeometrySolver::ContactGeometrySolver(
    const ProfilePoints& wheel, const ProfilePoints& rail, WheelSide side,
    const WheelProfilePreprocessingConfiguration& preparation,
    const ContactGeometryConfiguration& configuration)
    : configuration_(configuration),
      side_(side),
      smooth_outline_(preparation.equal_arc_length_rescan_step_meters > 0),
      wheel_nodes_(WheelProfilePreprocessing(preparation).LayControlNodes(wheel, side)),
      wheel_surface_(wheel_nodes_.lateral_meters, wheel_nodes_.vertical_meters),
      rail_surface_(RailSurface(rail, side, configuration.rail_profile_rescan_step_meters)) {
    if (wheel_surface_.size() < 3 || rail_surface_.size() < 3) {
        throw std::invalid_argument("ContactGeometrySolver: both profiles need at least three points");
    }
    if (!(configuration.nominal_rolling_radius_meters > 0) ||
        !std::isfinite(configuration.nominal_rolling_radius_meters)) {
        throw std::invalid_argument("ContactGeometrySolver: invalid nominal rolling radius");
    }
    if (!(configuration.envelope_bin_width_meters > 0) ||
        !std::isfinite(configuration.envelope_bin_width_meters)) {
        throw std::invalid_argument("ContactGeometrySolver: invalid envelope bin width");
    }
    if (!std::isfinite(configuration.rail_cant_radians)) {
        throw std::invalid_argument("ContactGeometrySolver: invalid rail cant");
    }
}

void ContactGeometrySolver::PrepareWorkspace(ContactGeometryWorkspace& workspace) const {
    const auto n = wheel_surface_.size();
    workspace.projected_.resize(n);
    workspace.lateral_.resize(n);
    workspace.vertical_.resize(n);
    workspace.scratch_.resize(3 * n);
    workspace.envelope_.Reserve(n);
}

ContactPatchSet ContactGeometrySolver::Solve(const ContactPoseScalars& pose,
                                            ContactGeometryWorkspace& workspace) const {
    PrepareWorkspace(workspace);
    const Projection projection(pose, configuration_.nominal_rolling_radius_meters);
    auto& points = workspace.projected_;
    for (std::size_t i = 0; i < points.size(); ++i) {
        points[i] = projection.Project(wheel_nodes_.lateral_meters[i], wheel_nodes_.vertical_meters[i],
                                       wheel_nodes_.height_slope[i]);
    }
    if (smooth_outline_) SmoothOutline(points);
    const auto n = MakeEnvelope(points, configuration_.envelope_bin_width_meters,
                                workspace.lateral_, workspace.vertical_);
    if (n < 2) return {};
    auto& envelope = workspace.envelope_;
    envelope.Fit(std::span(workspace.lateral_).first(n), std::span(workspace.vertical_).first(n),
                 workspace.scratch_);

    ContactPatchSet result;
    const double cant = side_ == WheelSide::kLeft ? configuration_.rail_cant_radians
                                                : -configuration_.rail_cant_radians;
    FindOverlaps(envelope, rail_surface_, [&](const Overlap& overlap, double right) {
        if (result.count < result.patches.size()) {
            result.patches[result.count++] =
                MakePatch(overlap, right, projection, envelope, wheel_surface_, rail_surface_, cant);
        }
    });
    return result;
}

}  // namespace orvd::wheel_rail_contact
