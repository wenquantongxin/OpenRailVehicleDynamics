#pragma once

#include <array>
#include <cstddef>
#include <span>

// Kalker's linear creep coefficients, as a function of the contact ellipse's
// shape and the material's Poisson ratio.
//
// These three numbers are what turns a creepage into a tangential stress at the
// leading edge of the contact patch. The table extends Kalker (1990),
// Appendix E, Table E3 with an additional column at a/b = 11.
//
// ## Two axes, collapsed to one
//
// The tabulation is two-dimensional — semi-axis ratio against Poisson ratio —
// but a material's Poisson ratio does not change while a vehicle runs. So the
// Poisson axis is collapsed once, when the table is built, and what remains is
// a one-dimensional lookup that the contact solver can call once per patch per
// step without thinking about it.
//
// The collapse is a quadratic through the three tabulated Poisson nodes
// (0, 1/4, 1/2). Three nodes admit exactly one quadratic, so this is not a
// fitting choice; the choice is to interpolate rather than to round to the
// nearest node, and it matters: steel sits at 0.28, between two nodes.
//
// ## The domain edge is a real discontinuity
//
// Outside [0.1, 11] the caller chooses between rejection and the
// slender-ellipse expansion. The change to the expansion is abrupt.

namespace orvd::wheel_rail_contact {

// The three coefficients: longitudinal, lateral, and the lateral/spin coupling.
//
// There is no fourth. Kalker's C33 (the pure spin coefficient) does not appear
// because the tangential solution this feeds resolves spin by marching across
// the patch rather than by a linear coefficient.
struct KalkerCoefficients {
    double longitudinal{0.0};
    double lateral{0.0};
    double lateral_spin{0.0};
};

// What to do when the semi-axis ratio leaves the tabulated domain.
enum class OutsideTableRule {
    // Refuse. Appropriate when a ratio that far from unity means the contact
    // geometry has gone wrong and continuing would hide it.
    kRefuse,
    // Continue with the slender-ellipse asymptotic expansion, discontinuously.
    kAsymptotic,
};

// The collapsed table, ready for lookup.
//
// Fixed-size throughout: constructing one allocates nothing and looking one up
// allocates nothing, which is what lets it live on the contact solver's hot
// path. Copying one is cheap enough to pass by value, but it is passed by
// reference everywhere for consistency with the rest of this layer.
class KalkerCoefficientTable {
  public:
    static constexpr std::size_t kNodeCount = 20;

    // Collapses the Poisson axis at the given ratio.
    //
    // Throws if the Poisson ratio is not in [0, 0.5]. The quadratic is exact at
    // the three nodes and interpolating within them is what it is for;
    // extrapolating outside the physical range of a Poisson ratio is not.
    [[nodiscard]] static KalkerCoefficientTable ForPoissonRatio(
        double poisson_ratio, OutsideTableRule outside_rule);

    // The coefficients at one semi-axis ratio a/b.
    //
    // Interpolate linearly in a/b, including between 10 and 11.
    [[nodiscard]] KalkerCoefficients At(double semi_axis_ratio) const;

    [[nodiscard]] double poisson_ratio() const { return poisson_ratio_; }
    [[nodiscard]] OutsideTableRule outside_rule() const { return outside_rule_; }

    // The tabulated semi-axis ratios, ascending. Exposed because a caller that
    // wants to know where the interpolant's corners are should read them rather
    // than re-derive them.
    [[nodiscard]] std::span<const double, kNodeCount> semi_axis_ratio_nodes() const;

    // The inclusive bounds outside which `outside_rule` applies.
    static constexpr double kSmallestTabulatedRatio = 0.1;
    static constexpr double kLargestTabulatedRatio = 11.0;

  private:
    KalkerCoefficientTable() = default;

    std::array<double, kNodeCount> longitudinal_{};
    std::array<double, kNodeCount> lateral_{};
    std::array<double, kNodeCount> lateral_spin_{};
    double poisson_ratio_{0.0};
    OutsideTableRule outside_rule_{OutsideTableRule::kRefuse};
};

}  // namespace orvd::wheel_rail_contact
