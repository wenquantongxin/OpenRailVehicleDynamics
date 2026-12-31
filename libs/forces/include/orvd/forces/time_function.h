#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "orvd/interpolation/natural_cubic_spline.h"

// Scalar inputs on the simulation clock. The table retains the stated times,
// including those which a nearly uniform spline evaluates on a regular grid.

namespace orvd::forces {

enum class TimeInterpolation { kNaturalCubic, kSmoothStep5 };

[[nodiscard]] std::string_view InterpolationWord(TimeInterpolation interpolation);
[[nodiscard]] std::optional<TimeInterpolation> ParseInterpolationWord(std::string_view word);

struct TimePoint {
    double time_seconds;
    double value;
    bool operator==(const TimePoint&) const = default;
};

struct TimeCurve {
    TimeInterpolation interpolation;
    std::vector<TimePoint> points;
    bool operator==(const TimeCurve&) const = default;
};

using TimeValue = std::variant<double, TimeCurve>;

// The step clock rounds to nanoseconds. Interpolation always uses the original table.
[[nodiscard]] double RoundStepTimeToNanosecond(double time_seconds);

struct TimeFunctionSample {
    double value;
    double derivative_per_second;
};

class CompiledTimeFunction {
  public:
    // Appends the rounded knots and the midpoints of nonconstant intervals in table order.
    CompiledTimeFunction(const TimeValue& input, const std::string& field,
                         std::vector<double>& required_step_times_seconds);

    // Outside the table the value stays at the nearer endpoint and the derivative vanishes.
    [[nodiscard]] TimeFunctionSample Evaluate(double time_seconds) const;

  private:
    std::variant<double, interpolation::NaturalCubicSpline, std::vector<TimePoint>> function_;
};

}  // namespace orvd::forces
