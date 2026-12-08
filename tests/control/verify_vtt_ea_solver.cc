#include "vtt_ea_solver.h"

#include <cmath>
#include <cstdio>

int main() {
    using namespace orvd::control::internal;
    using Eigen::MatrixXd;
    using Eigen::VectorXd;

    // The first variable is saturated, the second free, and the third fixed.
    MatrixXd a(3, 3);
    a << 1, 1, -1,
         1, 0,  0,
         0, 1,  0;
    VectorXd b(3), lower(3), upper(3), expected(3);
    b << 6, 4, 1;
    lower << 0, -2, 2;
    upper << 2, 8, 2;
    expected << 2, 3.5, 2;
    if (!SolveEaBoxLeastSquares(a, b, lower, upper).isApprox(expected, 1e-12)) {
        std::fputs("bounded least squares: incorrect solution on the free face\n", stderr);
        return 1;
    }

    // Unconstrained (10,-5) starts at (1,0) in the unit box. Releasing the
    // second coordinate takes it to the opposite bound; no variables remain free.
    Eigen::Matrix2d coupled;
    coupled << 1, 1, 0, 0.5;
    const auto corner = SolveEaBoxLeastSquares(coupled, Eigen::Vector2d(5, -2.5),
                                              Eigen::Vector2d::Zero(), Eigen::Vector2d::Ones());
    if (corner != Eigen::Vector2d::Ones()) {
        std::fputs("bounded least squares: the all-bound solution must be retained\n", stderr);
        return 1;
    }

    MatrixXd normals(3, 2);
    normals << 1, 0,
               0, 1,
               1, 1;
    b << 3, -4, 1;
    const auto multipliers = SolveEaNonnegativeLeastSquares(normals, b);
    if (!multipliers.isApprox(Eigen::Vector2d(2, 0), 1e-12)) {
        std::fputs("nonnegative least squares: incorrect signed-normal projection\n", stderr);
        return 1;
    }

    // Projection of [4,4,4] onto one channel's slew and amplitude bounds.
    a = MatrixXd::Identity(3, 3);
    b.setConstant(4.0);
    lower.setConstant(-2.5);
    upper.setConstant(2.5);
    VectorXd rate = VectorXd::Ones(3);
    expected << 1, 2, 2.5;
    const auto q = SolveEaRateQp(a, b, lower, upper, -rate, rate, VectorXd::Zero(3), 1);
    if (!q.accepted() || !q.x.isApprox(expected, 1e-12) || q.kkt > 1e-12) {
        std::fputs("rate-constrained QP: incorrect moves or certificate\n", stderr);
        return 1;
    }
    // The active first move and identical first rate bound give dependent
    // certificate normals. The second move can leave its initial rate bound.
    upper[0] = 1;
    b << 4, -3, 1;
    expected << 1, 0, 1;
    const auto warm = SolveEaRateQp(a, b, lower, upper, -rate, rate, q.x, 1);
    if (!warm.accepted() || !warm.x.isApprox(expected, 1e-12) || warm.kkt > 1e-12) {
        std::fputs("rate-constrained QP: could not release a warm-start bound\n", stderr);
        return 1;
    }
    return 0;
}
