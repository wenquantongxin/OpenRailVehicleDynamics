#include "track_profile_seam.h"

#include <cstddef>

namespace orvd::track_geometry::internal {
namespace {

// Hermite basis in the unit window, one row per value or derivative,
// first at the left endpoint and then at the right.
constexpr double kCubicBasis[4][4] = {
    {1, 0, -3, 2}, {0, 1, -2, 1}, {0, 0, 3, -2}, {0, 0, -1, 1},
};

constexpr double kQuinticBasis[6][6] = {
    {1.0, 0.0, 0.0, -10.0, 15.0, -6.0},
    {0.0, 1.0, 0.0, -6.0, 8.0, -3.0},
    {0.0, 0.0, 0.5, -1.5, 1.5, -0.5},
    {0.0, 0.0, 0.0, 10.0, -15.0, 6.0},
    {0.0, 0.0, 0.0, -4.0, 7.0, -3.0},
    {0.0, 0.0, 0.0, 0.5, -1.0, 0.5},
};

constexpr double kSepticBasis[8][8] = {
    {1, 0, 0, 0, -35, 84, -70, 20},
    {0, 1, 0, 0, -20, 45, -36, 10},
    {0, 0, 0.5, 0, -5, 10, -7.5, 2},
    {0, 0, 0, 1.0 / 6, -2.0 / 3, 1, -2.0 / 3, 1.0 / 6},
    {0, 0, 0, 0, 35, -84, 70, -20},
    {0, 0, 0, 0, -15, 39, -34, 10},
    {0, 0, 0, 0, 2.5, -7, 6.5, -2},
    {0, 0, 0, 0, -1.0 / 6, 0.5, -0.5, 1.0 / 6},
};

template <std::size_t N>
std::array<double, N> BuildSeam(const double (&basis)[N][N], double width,
                                const SeamEndpoint& start,
                                const SeamEndpoint& end) {
    std::array<double, N> coefficients{};
    std::size_t row = 0;
    for (const auto* endpoint : {&start, &end}) {
        double scale = 1.0;
        for (std::size_t j = 0; j < N / 2; ++j) {
            const double value = (*endpoint)[j] * scale;
            for (std::size_t i = 0; i < N; ++i) {
                coefficients[i] += value * basis[row][i];
            }
            ++row;
            scale *= width;
        }
    }
    // Return to powers of physical distance from the start of the window.
    double scale = 1.0;
    for (double& coefficient : coefficients) {
        coefficient /= scale;
        scale *= width;
    }
    return coefficients;
}

}  // namespace

std::array<double, 4> BuildCurvatureSeam(
    double width, SeamEndpoint start, SeamEndpoint end) {
    return BuildSeam(kCubicBasis, width, start, end);
}

std::array<double, 6> BuildGradeSeam(
    double width, SeamEndpoint start, SeamEndpoint end) {
    return BuildSeam(kQuinticBasis, width, start, end);
}

std::array<double, 8> BuildSuperelevationSeam(
    double width, SeamEndpoint start, SeamEndpoint end) {
    return BuildSeam(kSepticBasis, width, start, end);
}

}  // namespace orvd::track_geometry::internal
