#pragma once

#include <array>

namespace orvd::track_geometry::internal {

// Value and successive station derivatives at a window end.
using SeamEndpoint = std::array<double, 4>;

std::array<double, 4> BuildCurvatureSeam(
    double width, SeamEndpoint start, SeamEndpoint end);
std::array<double, 6> BuildGradeSeam(
    double width, SeamEndpoint start, SeamEndpoint end);
std::array<double, 8> BuildSuperelevationSeam(
    double width, SeamEndpoint start, SeamEndpoint end);

}  // namespace orvd::track_geometry::internal
