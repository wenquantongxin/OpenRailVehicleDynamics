#include "orvd/forces/time_function.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <numeric>
#include <stdexcept>

namespace orvd::forces {
namespace {

constexpr std::string_view kInterpolationWords[]{"natural_cubic", "smooth_step5"};

TimeFunctionSample SmoothStep(const std::vector<TimePoint>& points, double time) {
    if (time <= points.front().time_seconds) return {points.front().value, 0.0};
    if (time >= points.back().time_seconds) return {points.back().value, 0.0};
    const auto end = std::ranges::lower_bound(points, time, {}, &TimePoint::time_seconds);
    if (time == end->time_seconds) return {end->value, 0.0};
    const auto& start = *(end - 1);
    const double duration = end->time_seconds - start.time_seconds;
    const double s = (time - start.time_seconds) / duration;
    const double change = end->value - start.value;
    return {start.value + change * s * s * s * (10.0 - 15.0 * s + 6.0 * s * s),
            change * 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration};
}

}  // namespace

std::string_view InterpolationWord(TimeInterpolation interpolation) {
    return kInterpolationWords[static_cast<std::size_t>(interpolation)];
}

std::optional<TimeInterpolation> ParseInterpolationWord(std::string_view word) {
    const auto it = std::ranges::find(kInterpolationWords, word);
    if (it == std::end(kInterpolationWords)) return std::nullopt;
    return static_cast<TimeInterpolation>(it - kInterpolationWords);
}

double RoundStepTimeToNanosecond(double time_seconds) {
    return std::round(time_seconds * 1e9) * 1e-9;
}

CompiledTimeFunction::CompiledTimeFunction(
    const TimeValue& input, const std::string& field,
    std::vector<double>& required_step_times_seconds) {
    if (const auto* number = std::get_if<double>(&input)) {
        if (!std::isfinite(*number)) throw std::invalid_argument(field + " must be finite");
        function_ = *number;
        return;
    }
    const auto& curve = std::get<TimeCurve>(input);
    const auto& points = curve.points;
    if (points.size() < 2) throw std::invalid_argument(field + ".points needs at least two rows");
    std::vector<double> times, values;
    times.reserve(points.size());
    values.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto [time, value] = points[i];
        if (!std::isfinite(time) || (i && time <= times.back()))
            throw std::invalid_argument(std::format(
                "{}.points row {} time_seconds must be finite and strictly increasing", field,
                i + 1));
        if (!std::isfinite(value))
            throw std::invalid_argument(
                std::format("{}.points row {} value must be finite", field, i + 1));
        times.push_back(time);
        values.push_back(value);
    }
    if (curve.interpolation == TimeInterpolation::kNaturalCubic)
        function_.emplace<interpolation::NaturalCubicSpline>(times, values);
    else
        function_ = points;

    const auto* spline = std::get_if<interpolation::NaturalCubicSpline>(&function_);
    required_step_times_seconds.push_back(RoundStepTimeToNanosecond(times.front()));
    const auto append = [&](double time, std::size_t segment) {
        const double rounded = RoundStepTimeToNanosecond(time);
        if (rounded <= required_step_times_seconds.back())
            throw std::invalid_argument(std::format(
                "{}.points row {}: interval from {} to {} s is too short for the required "
                "steps on the nanosecond clock",
                field, segment + 2, times[segment], times[segment + 1]));
        required_step_times_seconds.push_back(rounded);
    };
    for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        bool varies = values[i] != values[i + 1];
        if (spline) {
            // Equal endpoint values do not imply a flat cubic between them.
            const auto& p = spline->polynomial(i);
            varies = p.linear != 0.0 || p.quadratic != 0.0 || p.cubic != 0.0;
        }
        if (varies) append(std::midpoint(times[i], times[i + 1]), i);
        append(times[i + 1], i);
    }
}

TimeFunctionSample CompiledTimeFunction::Evaluate(double time_seconds) const {
    if (const auto* value = std::get_if<double>(&function_)) return {*value, 0.0};
    if (const auto* spline = std::get_if<interpolation::NaturalCubicSpline>(&function_))
        return {spline->Evaluate(time_seconds), spline->EvaluateFirstDerivative(time_seconds)};
    return SmoothStep(std::get<std::vector<TimePoint>>(function_), time_seconds);
}

}  // namespace orvd::forces
