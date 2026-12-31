#include "orvd/interpolation/natural_cubic_spline.h"

#include <type_traits>
#include <utility>

static_assert(std::is_same_v<
              decltype(std::declval<const orvd::interpolation::NaturalCubicSpline&>()
                           .Evaluate(0.0)),
              double>);
static_assert(std::is_same_v<
              decltype(std::declval<orvd::interpolation::NaturalCubicSpline&&>()
                           .nodal_slopes()),
              std::vector<double>>);
