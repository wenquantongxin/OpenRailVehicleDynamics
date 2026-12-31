#pragma once

#include <cstddef>
#include <span>
#include <utility>
#include <vector>

// Natural cubic interpolation of scalar samples. Evaluation does not allocate.
// Uniform grids use a tridiagonal solve for nodal slopes. Other grids use
// interior second derivatives to recover the slopes. The two constructions
// agree analytically but may differ in the last bits.
//
// Spacing within the uniformity tolerance selects the grid x0 + i*h, where
// h is the first spacing. The declared first and last knots remain exact.
// Outside the interval the value is held at the nearest endpoint and both
// derivatives vanish. At the endpoints the first derivative is the interior
// one-sided slope and the second derivative is exactly zero.

namespace orvd::interpolation {

class NaturalCubicSpline {
   public:
    // Builds the spline over the given knots and values.
    //
    // Throws std::invalid_argument when the two spans differ in length, when
    // fewer than two points are given, when any value is not finite, or when
    // the knots are not strictly increasing. Throws std::runtime_error when the
    // resulting tridiagonal system is singular; the threshold is absolute, so a
    // grid whose spacings are far below the scale of its values can be refused
    // on the general path while an equally spaced one is not.
    NaturalCubicSpline(std::span<const double> knots,
                       std::span<const double> values);

    // The effective knot on the general or uniform grid. Endpoints retain their input abscissae.
    [[nodiscard]] double knot(std::size_t index) const;
    // The segment polynomial uses t = (x - knot(i)) * inverse_spacing.
    struct SegmentPolynomial {
        double constant{}, linear{}, quadratic{}, cubic{}, inverse_spacing{};
    };
    [[nodiscard]] const SegmentPolynomial& polynomial(std::size_t index) const {
        return segments_[index];
    }
    [[nodiscard]] std::size_t segment_at(double abscissa) const { return Locate(abscissa).segment; }
    [[nodiscard]] double Evaluate(double abscissa) const;
    [[nodiscard]] double EvaluateFirstDerivative(double abscissa) const;
    [[nodiscard]] double EvaluateSecondDerivative(double abscissa) const;

    // The slopes at the knots, suitable for constructing a Hermite interpolant.
    [[nodiscard]] std::span<const double> nodal_slopes() const & {
        return nodal_slopes_;
    }
    [[nodiscard]] std::vector<double> nodal_slopes() && {
        return std::move(nodal_slopes_);
    }
    [[nodiscard]] std::vector<double> nodal_slopes() const && {
        return nodal_slopes_;
    }

    // Which construction path ran. See the class comment: this is data, not a
    // caller preference.
    [[nodiscard]] bool is_uniform() const { return is_uniform_; }
    [[nodiscard]] std::size_t size() const { return values_.size(); }

   private:
    friend class NaturalCubicSplineWorkspace;

    NaturalCubicSpline() = default;
    void Fit(std::span<const double> knots, std::span<const double> values,
             std::span<double> scratch);

    struct SegmentCoefficients : SegmentPolynomial {
        double inverse_spacing_squared{0.0};
    };

    struct Location {
        std::size_t segment{0};
        double local_parameter{0.0};
    };

    [[nodiscard]] Location Locate(double abscissa) const;

    // Only the nonuniform grid uses the stored knots.
    std::vector<double> knots_;
    std::vector<double> values_;
    std::vector<double> nodal_slopes_;
    std::vector<SegmentCoefficients> segments_;
    double first_knot_{0.0};
    double last_knot_{0.0};
    double uniform_spacing_{0.0};
    double inverse_uniform_spacing_{0.0};
    bool is_uniform_{false};
};

// Storage for repeatedly fitting a spline to changing samples.
class NaturalCubicSplineWorkspace {
  public:
    // Fits of up to this many points will not allocate.
    void Reserve(std::size_t count);

    // The returned spline belongs to this workspace and is replaced by the next fit.
    [[nodiscard]] const NaturalCubicSpline& Fit(std::span<const double> knots,
                                                std::span<const double> values) &;

  private:
    std::vector<double> scratch_;
    NaturalCubicSpline spline_;
};

}  // namespace orvd::interpolation
