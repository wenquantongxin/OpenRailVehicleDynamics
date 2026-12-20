#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace orvd::wheel_rail_contact::internal {

inline std::vector<double> ChordParameters(std::span<const double> y, std::span<const double> z) {
    std::vector<double> t(y.size());
    for (std::size_t i = 1; i < y.size(); ++i) {
        t[i] = t[i - 1] + std::hypot(y[i] - y[i - 1], z[i] - z[i - 1]);
    }
    return t;
}

// Visit the turning points of a t³ + b t² + c t + d in (0, 1), in order.
inline void ForEachExtremum(double a, double b, double c, auto visit) {
    const auto interior = [&](double t) {
        if (t > 0.0 && t < 1.0) visit(t);
    };
    if (a == 0.0) {
        if (b != 0.0) interior(-c / (2.0 * b));
        return;
    }
    const double discriminant = b * b - 3.0 * a * c;
    if (discriminant <= 0.0) return;

    // Use the product of the roots to avoid cancellation in the smaller one.
    const double q = -b - std::copysign(std::sqrt(discriminant), b);
    const double first = q / (3.0 * a);
    const double second = c / q;
    interior(std::min(first, second));
    interior(std::max(first, second));
}

}  // namespace orvd::wheel_rail_contact::internal
