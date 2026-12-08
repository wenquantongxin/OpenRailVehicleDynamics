#include "vtt_ea_solver.h"

#include <Eigen/QR>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace orvd::control::internal {
namespace {

using Eigen::Index;
using Eigen::MatrixXd;
using Eigen::VectorXd;

// Fix the variables on active bounds, then solve for the remaining variables.
// Rank-revealing QR also handles dependent normals in the KKT certificate.
VectorXd FreeSolution(const MatrixXd& a, const VectorXd& b, const VectorXd& x,
                      const std::vector<int>& side, const std::vector<Index>& free) {
    VectorXd rhs = b;
    for (Index i = 0; i < x.size(); ++i)
        if (side[i] != 0) rhs -= a.col(i) * x[i];
    return a(Eigen::all, free).eval().completeOrthogonalDecomposition().solve(rhs);
}

VectorXd BoundedLeastSquares(const MatrixXd& a, const VectorXd& b, const VectorXd& lower,
                             const VectorXd& upper, double gradient_tolerance,
                             double cost_tolerance, Index iterations) {
    const Index n = a.cols();
    std::vector<int> side(n);
    VectorXd x = VectorXd::Zero(n);
    std::vector<Index> free;
    auto free_columns = [&] {
        free.clear();
        for (Index i = 0; i < n; ++i)
            if (side[i] == 0) free.push_back(i);
    };

    // Eliminate collapsed bounds before the first unconstrained solve.
    for (Index i = 0; i < n; ++i) {
        if (upper[i] - lower[i] <= 1e-9) {
            side[i] = 2;
            x[i] = (lower[i] + upper[i]) * 0.5;
        }
    }
    free_columns();
    while (!free.empty()) {
        const VectorXd z = FreeSolution(a, b, x, side, free);
        bool clipped = false;
        for (Index j = 0; j < z.size(); ++j) {
            const Index i = free[j];
            x[i] = std::clamp(z[j], lower[i], upper[i]);
            if (z[j] <= lower[i] || z[j] >= upper[i]) {
                side[i] = z[j] <= lower[i] ? -1 : 1;
                clipped = true;
            }
        }
        if (!clipped) break;
        free_columns();
    }

    VectorXd residual = a * x - b;
    for (Index iter = 0; iter < iterations; ++iter) {
        const VectorXd g = a.transpose() * residual;
        Index release = -1;
        double violation = gradient_tolerance;
        for (Index i = 0; i < n; ++i) {
            if (std::abs(side[i]) == 1 && side[i] * g[i] > violation) {
                violation = side[i] * g[i];
                release = i;
            }
        }
        if (release < 0) break;
        side[release] = 0;
        for (;;) {
            free_columns();
            if (free.empty()) break;
            const VectorXd z = FreeSolution(a, b, x, side, free);
            double alpha = 1.0;
            Index hit = -1;
            for (Index j = 0; j < z.size(); ++j) {
                const Index i = free[j];
                const double bound = std::clamp(z[j], lower[i], upper[i]);
                if (bound != z[j]) {
                    const double ratio = (bound - x[i]) / (z[j] - x[i]);
                    if (ratio < alpha || hit < 0) {
                        alpha = ratio;
                        hit = j;
                    }
                }
            }
            for (Index j = 0; j < z.size(); ++j) {
                const Index i = free[j];
                x[i] = hit < 0 ? z[j] : (1.0 - alpha) * x[i] + alpha * z[j];
            }
            if (hit < 0) break;
            const Index i = free[hit];
            side[i] = z[hit] < lower[i] ? -1 : 1;
            x[i] = side[i] < 0 ? lower[i] : upper[i];
        }
        const double old_cost = residual.squaredNorm();
        residual = a * x - b;
        if (cost_tolerance > 0.0 && old_cost - residual.squaredNorm() < cost_tolerance * old_cost)
            break;
    }
    return x;
}

}  // namespace

VectorXd SolveEaBoxLeastSquares(const MatrixXd& a, const VectorXd& b, const VectorXd& lower,
                                const VectorXd& upper) {
    return BoundedLeastSquares(a, b, lower, upper, 1e-10, 1e-10, 100);
}

VectorXd SolveEaNonnegativeLeastSquares(const MatrixXd& a, const VectorXd& b) {
    const double tolerance = std::numeric_limits<double>::epsilon() *
                             static_cast<double>(a.rows() + a.cols()) * a.norm() * b.norm();
    return BoundedLeastSquares(a, b, VectorXd::Zero(a.cols()),
                               VectorXd::Constant(a.cols(), std::numeric_limits<double>::infinity()),
                               tolerance, 0.0, 3 * a.cols());
}

}  // namespace orvd::control::internal
