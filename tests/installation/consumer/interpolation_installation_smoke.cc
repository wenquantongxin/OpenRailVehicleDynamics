#include "orvd/interpolation/natural_cubic_spline.h"

int main() {
    const double knots[]{0.0, 1.0, 2.0};
    const double values[]{0.0, 2.0, 4.0};
    orvd::interpolation::NaturalCubicSplineWorkspace workspace;
    const auto& spline = workspace.Fit(knots, values);
    return spline.Evaluate(1.5) == 3.0 ? 0 : 1;
}
