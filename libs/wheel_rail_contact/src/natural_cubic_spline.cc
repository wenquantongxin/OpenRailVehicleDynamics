#include "orvd/wheel_rail_contact/natural_cubic_spline.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace orvd::wheel_rail_contact {
namespace {

// The spacing-equality tolerance. Absolute in the abscissa's own units plus a
// relative part referenced to the first spacing, because a profile stated in
// metres and a station coordinate stated in metres differ by four orders of
// magnitude in spacing and one fixed number cannot serve both.
constexpr double kUniformSpacingAbsoluteTolerance = 1.0e-12;
constexpr double kUniformSpacingRelativeTolerance = 1.0e-9;

// The pivot below which the tridiagonal solve is refused. Absolute and
// unscaled: a scaled threshold would accept systems whose solution is noise.
constexpr double kSingularPivot = 1.0e-15;

// Snapping tolerance on the local parameter, so that evaluating at a knot from
// either side returns the tabulated value exactly rather than the polynomial's
// last-bit approximation to it.
constexpr double kLocalParameterSnap = 1.0e-12;

[[noreturn]] void Reject(const std::string& detail) {
    throw std::invalid_argument("natural cubic spline: " + detail);
}

[[noreturn]] void RejectSingular(const std::string& where) {
    throw std::runtime_error("natural cubic spline: singular tridiagonal system" +
                             where);
}

bool SpacingsAreUniform(std::span<const double> spacings) {
    const double reference = spacings.front();
    const double tolerance = kUniformSpacingAbsoluteTolerance +
                             kUniformSpacingRelativeTolerance * std::abs(reference);
    for (const double spacing : spacings) {
        if (!(std::abs(spacing - reference) <= tolerance)) {
            return false;
        }
    }
    return true;
}

struct Row {
    double lower, diagonal, upper, rhs;
};

// Thomas elimination. Generate each row once, storing the reduced right-hand
// side in the solution. A moving profile reuses both buffers at every pose.
void SolveTridiagonal(std::span<double> solution, std::span<double> upper, auto row) {
    for (std::size_t i = 0; i < solution.size(); ++i) {
        auto [a, b, c, rhs] = row(i);
        if (i > 0) {
            b -= a * upper[i - 1];
            rhs -= a * solution[i - 1];
        }
        if (std::abs(b) < kSingularPivot) RejectSingular(i == 0 ? " at row 0" : "");
        upper[i] = c / b;
        solution[i] = rhs / b;
    }
    for (std::size_t i = solution.size(); i > 1; --i) {
        solution[i - 2] -= upper[i - 2] * solution[i - 1];
    }
}

// On a uniform grid solve for slopes directly, keeping the pivot independent
// of the spacing. On a general grid solve for the interior second derivatives.
void SolveNodalSlopes(std::span<const double> z, std::span<const double> h, bool uniform,
                      std::span<double> slopes, std::span<double> scratch) {
    const auto n = z.size();
    if (n == 2) {
        slopes[0] = slopes[1] = (z[1] - z[0]) / h[0];
        return;
    }
    const auto upper = scratch.first(n);
    if (uniform) {
        const double inverse = 1.0 / h[0];
        SolveTridiagonal(slopes, upper, [&](std::size_t i) -> Row {
            if (i == 0) return {0, 2, 1, 3 * (z[1] - z[0]) * inverse};
            if (i == n - 1) return {1, 2, 0, 3 * (z[i] - z[i - 1]) * inverse};
            return {1, 4, 1, 3 * (z[i + 1] - z[i - 1]) * inverse};
        });
        return;
    }

    const auto moments = scratch.subspan(n, n);
    moments.front() = moments.back() = 0.0;
    SolveTridiagonal(moments.subspan(1, n - 2), upper, [&](std::size_t i) -> Row {
        const double before = h[i], after = h[i + 1];
        const double forward = (z[i + 2] - z[i + 1]) / after;
        const double backward = (z[i + 1] - z[i]) / before;
        return {before, 2 * (before + after), after, 6 * (forward - backward)};
    });
    for (std::size_t i = 0; i + 1 < n; ++i) {
        slopes[i] = (z[i + 1] - z[i]) / h[i] - h[i] / 6 * (2 * moments[i] + moments[i + 1]);
    }
    slopes.back() = (z.back() - z[n - 2]) / h.back() + h.back() / 6 * moments[n - 2];
}

}  // namespace

NaturalCubicSpline::NaturalCubicSpline(std::span<const double> knots,
                                       std::span<const double> values) {
    std::vector<double> scratch(3 * knots.size());
    Fit(knots, values, scratch);
}

void NaturalCubicSpline::Reserve(std::size_t count) {
    knots_.reserve(count);
    values_.reserve(count);
    nodal_slopes_.reserve(count);
    segments_.reserve(count - 1);
}

void NaturalCubicSpline::Fit(std::span<const double> knots, std::span<const double> values,
                             std::span<double> scratch) {
    if (knots.size() != values.size()) {
        Reject("the knots and the values must have the same length, but there are " +
               std::to_string(knots.size()) + " and " +
               std::to_string(values.size()));
    }
    if (knots.size() < 2) {
        Reject("at least two points are required, but " +
               std::to_string(knots.size()) + " were given");
    }
    for (const double knot : knots) {
        if (!std::isfinite(knot)) {
            Reject("a knot is not finite");
        }
    }
    for (const double value : values) {
        if (!std::isfinite(value)) {
            Reject("a value is not finite");
        }
    }

    const std::size_t count = knots.size();
    const auto spacings = scratch.first(count - 1);
    for (std::size_t node = 0; node + 1 < count; ++node) {
        const double spacing = knots[node + 1] - knots[node];
        if (!(spacing > 0.0)) {
            Reject("the knots must be strictly increasing, but the one at index " +
                   std::to_string(node + 1) + " does not exceed its predecessor");
        }
        spacings[node] = spacing;
    }

    values_.assign(values.begin(), values.end());
    first_knot_ = knots.front();
    last_knot_ = knots.back();
    is_uniform_ = SpacingsAreUniform(spacings);

    if (is_uniform_) {
        uniform_spacing_ = spacings.front();
        inverse_uniform_spacing_ = 1.0 / uniform_spacing_;
    } else {
        knots_.assign(knots.begin(), knots.end());
    }
    nodal_slopes_.resize(count);
    SolveNodalSlopes(values, spacings, is_uniform_, nodal_slopes_, scratch.subspan(count));

    segments_.resize(count - 1);
    for (std::size_t segment = 0; segment + 1 < count; ++segment) {
        const double left_value = values_[segment];
        const double right_value = values_[segment + 1];
        const double left_slope = nodal_slopes_[segment];
        const double right_slope = nodal_slopes_[segment + 1];
        const double spacing = is_uniform_ ? uniform_spacing_ : spacings[segment];
        const double inverse_spacing =
            is_uniform_ ? inverse_uniform_spacing_ : (1.0 / spacing);
        SegmentCoefficients& coefficients = segments_[segment];
        coefficients.constant = left_value;
        coefficients.linear = spacing * left_slope;
        coefficients.quadratic = -3.0 * left_value + 3.0 * right_value -
                                 2.0 * spacing * left_slope - spacing * right_slope;
        coefficients.cubic = 2.0 * left_value - 2.0 * right_value +
                             spacing * left_slope + spacing * right_slope;
        coefficients.inverse_spacing = inverse_spacing;
        coefficients.inverse_spacing_squared = inverse_spacing * inverse_spacing;
    }
}

double NaturalCubicSpline::knot(std::size_t index) const {
    if (!is_uniform_)
        return knots_[index];
    return index + 1 == size() ? last_knot_ : first_knot_ + index * uniform_spacing_;
}

NaturalCubicSpline::Location NaturalCubicSpline::Locate(double abscissa) const {
    const std::size_t last_segment = segments_.size() - 1;
    if (abscissa <= first_knot_) {
        return Location{0, 0.0};
    }
    if (abscissa >= last_knot_) {
        return Location{last_segment, 1.0};
    }

    std::size_t segment = 0;
    double local_parameter = 0.0;
    if (is_uniform_) {
        const double scaled = (abscissa - first_knot_) * inverse_uniform_spacing_;
        const double floored = std::floor(scaled);
        if (!(floored < static_cast<double>(segments_.size()))) {
            return Location{last_segment, 1.0};
        }
        segment = static_cast<std::size_t>(floored);
        local_parameter = scaled - floored;
    } else {
        const auto upper =
            std::upper_bound(knots_.begin(), knots_.end(), abscissa);
        const std::size_t upper_index =
            static_cast<std::size_t>(upper - knots_.begin());
        if (upper_index == 0) {
            return Location{0, 0.0};
        }
        segment = upper_index - 1;
        if (segment > last_segment) {
            return Location{last_segment, 1.0};
        }
        local_parameter =
            (abscissa - knots_[segment]) * segments_[segment].inverse_spacing;
    }

    if (local_parameter <= kLocalParameterSnap) {
        return Location{segment, 0.0};
    }
    if (local_parameter >= 1.0 - kLocalParameterSnap) {
        if (segment + 1 > last_segment) {
            return Location{last_segment, 1.0};
        }
        return Location{segment + 1, 0.0};
    }
    return Location{segment, local_parameter};
}

double NaturalCubicSpline::Evaluate(double abscissa) const {
    if (abscissa <= first_knot_) {
        return values_.front();
    }
    if (abscissa >= last_knot_) {
        return values_.back();
    }
    const Location location = Locate(abscissa);
    const SegmentCoefficients& coefficients = segments_[location.segment];
    const double t = location.local_parameter;
    return ((coefficients.cubic * t + coefficients.quadratic) * t +
            coefficients.linear) *
               t +
           coefficients.constant;
}

double NaturalCubicSpline::EvaluateFirstDerivative(double abscissa) const {
    // Strictly outside only. At a boundary knot the interior one-sided slope is
    // the answer a consumer needs, so the flat hold of `Evaluate` deliberately
    // does not extend to the derivative there.
    if (abscissa < first_knot_ || abscissa > last_knot_) {
        return 0.0;
    }
    const Location location = Locate(abscissa);
    const SegmentCoefficients& coefficients = segments_[location.segment];
    const double t = location.local_parameter;
    return coefficients.inverse_spacing *
           (coefficients.linear + 2.0 * coefficients.quadratic * t +
            3.0 * coefficients.cubic * t * t);
}

NaturalCubicSpline::ValueAndFirstDerivative
NaturalCubicSpline::EvaluateValueAndFirstDerivativeForFiniteAbscissa(
    double abscissa) const {
    if (abscissa < first_knot_) {
        return ValueAndFirstDerivative{values_.front(), 0.0};
    }
    if (abscissa > last_knot_) {
        return ValueAndFirstDerivative{values_.back(), 0.0};
    }

    const Location location = Locate(abscissa);
    const SegmentCoefficients& coefficients = segments_[location.segment];
    const double t = location.local_parameter;
    const double value =
        abscissa <= first_knot_
            ? values_.front()
            : (abscissa >= last_knot_
                   ? values_.back()
                   : ((coefficients.cubic * t + coefficients.quadratic) * t +
                      coefficients.linear) *
                             t +
                         coefficients.constant);
    const double first_derivative =
        coefficients.inverse_spacing *
        (coefficients.linear + 2.0 * coefficients.quadratic * t +
         3.0 * coefficients.cubic * t * t);
    return ValueAndFirstDerivative{value, first_derivative};
}

double NaturalCubicSpline::EvaluateSecondDerivative(double abscissa) const {
    // Inclusive at both boundary knots, which makes the natural boundary
    // condition exact instead of leaving rounding noise where the contract says
    // zero.
    if (abscissa <= first_knot_ || abscissa >= last_knot_) {
        return 0.0;
    }
    const Location location = Locate(abscissa);
    const SegmentCoefficients& coefficients = segments_[location.segment];
    const double t = location.local_parameter;
    return coefficients.inverse_spacing_squared *
           (2.0 * coefficients.quadratic + 6.0 * coefficients.cubic * t);
}

}  // namespace orvd::wheel_rail_contact
