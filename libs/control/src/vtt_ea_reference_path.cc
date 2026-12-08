#include "orvd/control/vtt_ea_reference_path.h"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace orvd::control {
namespace {

using Point = Eigen::Vector2d;

struct Obstacle {
    double x, y, half_length, half_width;
};

}  // namespace

// Not-a-knot cubic interpolation of the sampled centreline in cumulative arc length.
struct VttEaReferencePath::Spline {
    struct Node {
        double arc{};
        Point xy, linear, quadratic, cubic;
    };
    std::vector<Node> nodes;

    Spline(const VttEaRoadTask& road, const std::array<double, 4>& station,
           const std::array<double, 4>& offset) {
        const double intervals = std::round((road.road_max_x - road.road_min_x) / road.sample_spacing);
        if (!(std::isfinite(intervals) && intervals >= 3.))
            throw std::invalid_argument("not-a-knot interpolation needs four ordered samples");
        const auto count = static_cast<std::size_t>(intervals) + 1;
        nodes.resize(count);
        const double step = (road.road_min_x + road.sample_spacing) - road.road_min_x;
        for (std::size_t i = 0; i < count; ++i) {
            const double x = road.road_min_x + static_cast<double>(i) * step;
            const std::size_t j = x < station[1] ? 0 : x < station[2] ? 1 : 2;
            const double f = std::clamp((x - station[j]) / (station[j + 1] - station[j]), 0., 1.);
            const double blend = f * f * f * (10. - 15. * f + 6. * f * f);
            nodes[i].xy = {x, offset[j] + blend * (offset[j + 1] - offset[j])};
            if (i != 0)
                nodes[i].arc = nodes[i - 1].arc + (nodes[i].xy - nodes[i - 1].xy).norm();
        }

        // Solve the tridiagonal system for the tangents of the interpolating cubics.
        const std::size_t last = count - 1;
        std::vector<double> h(last), lower(count), diagonal(count), upper(count);
        std::vector<Point> secant(last);
        for (std::size_t i = 0; i < last; ++i) {
            h[i] = nodes[i + 1].arc - nodes[i].arc;
            secant[i] = (nodes[i + 1].xy - nodes[i].xy) / h[i];
        }
        for (std::size_t i = 1; i < last; ++i) {
            lower[i] = h[i];
            diagonal[i] = 2. * (h[i - 1] + h[i]);
            upper[i] = h[i - 1];
            nodes[i].linear = 3. * (h[i] * secant[i - 1] + h[i - 1] * secant[i]);
        }

        // Equal third derivatives on the first two and last two segments.
        diagonal[0] = h[1];
        upper[0] = nodes[2].arc - nodes[0].arc;
        nodes[0].linear = ((h[0] + 2. * upper[0]) * h[1] * secant[0] +
                           h[0] * h[0] * secant[1]) / upper[0];
        diagonal[last] = h[last - 2];
        lower[last] = nodes[last].arc - nodes[last - 2].arc;
        const double end_h = h.back();
        nodes[last].linear = (end_h * end_h * secant[last - 2] +
                              (2. * lower[last] + end_h) * h[last - 2] * secant.back()) / lower[last];
        for (std::size_t i = 1; i < count; ++i) {
            const double multiplier = lower[i] / diagonal[i - 1];
            diagonal[i] -= multiplier * upper[i - 1];
            nodes[i].linear -= multiplier * nodes[i - 1].linear;
        }
        nodes[last].linear /= diagonal[last];
        for (std::size_t i = last; i-- > 0;) {
            nodes[i].linear = (nodes[i].linear - upper[i] * nodes[i + 1].linear) / diagonal[i];
            const Point t = (nodes[i].linear + nodes[i + 1].linear - 2. * secant[i]) / h[i];
            nodes[i].quadratic = (secant[i] - nodes[i].linear) / h[i] - t;
            nodes[i].cubic = t / h[i];
        }
    }

    const Node& Piece(double arc) const {
        const auto after = std::upper_bound(nodes.begin() + 1, nodes.end() - 1, arc,
                                            [](double s, const Node& node) { return s < node.arc; });
        return *(after - 1);
    }

    Point Value(double arc) const {
        if (arc < 0. || arc > nodes.back().arc) {
            const auto& end = arc < 0. ? nodes.front() : nodes.back();
            return {end.xy.x() + arc - end.arc, end.xy.y()};
        }
        const auto& n = Piece(arc);
        const double s = arc - n.arc;
        return n.xy + s * n.linear + (s * s) * n.quadratic + (s * s * s) * n.cubic;
    }

    Point Tangent(double arc) const {
        if (arc < 0. || arc > nodes.back().arc) return {1., 0.};
        const auto& n = Piece(arc);
        const double s = arc - n.arc;
        return n.linear + (2. * s) * n.quadratic + (3. * s * s) * n.cubic;
    }

    double Project(const Point& p) const {
        if (p.x() < nodes.front().xy.x()) return p.x() - nodes.front().xy.x();
        if (p.x() > nodes.back().xy.x()) return nodes.back().arc + p.x() - nodes.back().xy.x();
        double nearest = std::numeric_limits<double>::infinity();
        double arc = 0.;
        std::size_t segment = 0;
        for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
            const Point d = nodes[i + 1].xy - nodes[i].xy;
            const Point delta = p - nodes[i].xy;
            const double fraction = std::clamp(delta.dot(d) / d.squaredNorm(), 0., 1.);
            const double distance = (delta - fraction * d).squaredNorm();
            if (distance < nearest) {
                nearest = distance;
                segment = i;
                arc = nodes[i].arc + fraction * (nodes[i + 1].arc - nodes[i].arc);
            }
        }
        const double lo = nodes[segment == 0 ? 0 : segment - 1].arc;
        const double hi = nodes[std::min(segment + 2, nodes.size() - 1)].arc;
        for (int i = 0; i < 3; ++i) {
            const auto& n = Piece(arc);
            const Point residual = Value(arc) - p;
            const Point first = Tangent(arc);
            const Point second = 2. * n.quadratic + (6. * (arc - n.arc)) * n.cubic;
            const double denominator = first.squaredNorm() + residual.dot(second);
            if (denominator <= 0.) break;
            arc = std::clamp(arc - residual.dot(first) / denominator, lo, hi);
        }
        return arc;
    }

    double Behind(double front_arc, const Point& front, double distance) const {
        double lo = front_arc - 2. * distance, hi = front_arc;
        for (int i = 0; i < 40; ++i) {
            const double mid = (lo + hi) / 2.;
            if ((Value(mid) - front).norm() > distance)
                lo = mid;
            else
                hi = mid;
        }
        return (lo + hi) / 2.;
    }
};

VttEaReferencePath::VttEaReferencePath(const VttEaRoadTask& task, double length, double width,
                                       double hinge) {
    std::array<Obstacle, 2> obstacles{{
        {task.circle_x, task.circle_y, task.circle_radius, task.circle_radius},
        {task.rectangle_x, task.rectangle_y, task.rectangle_length / 2., task.rectangle_width / 2.}}};
    if (obstacles[1].x < obstacles[0].x) std::swap(obstacles[0], obstacles[1]);
    double lower = task.road_min_y + width / 2. + task.clearance;
    double upper = task.road_max_y - width / 2. - task.clearance;
    for (const auto& obstacle : obstacles) {
        const double reserve = obstacle.half_width + width / 2. + task.clearance;
        if (obstacle.y < 0.) lower = std::max(lower, obstacle.y + reserve);
        else upper = std::min(upper, obstacle.y - reserve);
    }
    if (lower > upper) throw std::invalid_argument("no common lateral clearance between obstacles");
    const double offset = lower <= 0. && 0. <= upper ? 0. : (lower + upper) / 2.;
    const double onset = obstacles.front().x - obstacles.front().half_length;
    const double end = obstacles.back().x + obstacles.back().half_length + length / 2.;
    offsets_ = {0., offset, offset, 0.};
    const std::array<double, 4> stations{0., onset, end, end + 4. * hinge};
    spline_ = std::make_shared<Spline>(task, stations, offsets_);
}

std::vector<std::array<double, 4>> VttEaReferencePath::Preview(
    const std::array<double, 18>& state, double hinge, int horizon, double period_seconds) const {
    const Point lead{state[0], state[1]};
    const double start = spline_->Project(lead);
    const Point tangent = spline_->Tangent(start);
    const double heading = std::atan2(tangent.y(), tangent.x());
    const double speed = std::max(0., state[9] * std::cos(heading) + state[10] * std::sin(heading));
    const Point left{-std::sin(state[2]), std::cos(state[2])};
    std::vector<std::array<double, 4>> preview(static_cast<std::size_t>(horizon));
    for (std::size_t k = 0; k < preview.size(); ++k) {
        double arc = start + speed * period_seconds * static_cast<double>(k + 1);
        Point front = spline_->Value(arc);
        preview[k][0] = (front - lead).dot(left);
        for (std::size_t body = 0; body < 3; ++body) {
            arc = spline_->Behind(arc, front, body == 1 ? 2. * hinge : hinge);
            const Point rear = spline_->Value(arc);
            const Point chord = front - rear;
            const double error = std::atan2(chord.y(), chord.x()) - state[3 * body + 2];
            constexpr double pi = std::numbers::pi;
            const double shifted = error + pi;
            preview[k][1 + body] = (shifted - (2. * pi) * std::floor(shifted / (2. * pi))) - pi;
            front = rear;
        }
    }
    return preview;
}
}  // namespace orvd::control
