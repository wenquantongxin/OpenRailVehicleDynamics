#include "vtt_ea_solver.h"

#include <Eigen/QR>
#include <Eigen/SVD>
#include <Eigen/SparseCore>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <vector>

namespace orvd::control::internal {
namespace {

using Eigen::Index;
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Face = std::vector<int>;
constexpr double kStrictKkt = 1e-7;
constexpr double kApproximateKkt = 1e-2;
constexpr double kEpsilon = std::numeric_limits<double>::epsilon();

VectorXd MovesAndChanges(const VectorXd& x, Index channels) {
    const Index n = x.size();
    VectorXd values(2 * n);
    values << x, x;
    values.tail(n - channels) -= x.head(n - channels);
    return values;
}

MatrixXd ConstraintNormals(const std::vector<Index>& rows, Index n, Index channels) {
    MatrixXd normals = MatrixXd::Zero(n, static_cast<Index>(rows.size()));
    for (Index j = 0; j < normals.cols(); ++j) {
        const Index row = rows[j];
        normals(row % n, j) = 1;
        if (row >= n + channels) normals(row - n - channels, j) = -1;
    }
    return normals;
}

// Active bounds pin a variable. An active difference joins adjacent moves of
// its channel. Each unpinned chain contributes one orthonormal free direction.
Eigen::SparseMatrix<double> FreeDirections(const Face& face, Index n, Index channels) {
    std::vector<Index> root(n), size(n), column(n, -1);
    std::vector<bool> pinned(n);
    for (Index i = 0; i < n; ++i) {
        root[i] = i >= channels && face[n + i] != 0 ? root[i - channels] : i;
        ++size[root[i]];
        if (face[i] != 0 || (i < channels && face[n + i] != 0)) pinned[root[i]] = true;
    }
    Index count = 0;
    for (Index i = 0; i < n; ++i)
        if (size[i] != 0 && !pinned[i]) column[i] = count++;
    std::vector<Eigen::Triplet<double>> entries;
    entries.reserve(n);
    for (Index i = 0; i < n; ++i) {
        const Index group = root[i];
        if (!pinned[group])
            entries.emplace_back(i, column[group], 1.0 / std::sqrt(static_cast<double>(size[group])));
    }
    Eigen::SparseMatrix<double> z(n, count);
    z.setFromTriplets(entries.begin(), entries.end());
    return z;
}

// TwoSum plus the exact product residual prevents cancellation in Aᵀ(Ax-b)
// from hiding a multiplier of the wrong sign on an almost stationary face.
template <class Row>
double AccurateDot(const Row& row, const VectorXd& x, double offset = 0.0) {
    double sum = offset, correction = 0.0;
    for (Index i = 0; i < x.size(); ++i) {
        const double product = row[i] * x[i];
        const double next = sum + product;
        const double increment = next - sum;
        correction += ((sum - (next - increment)) + (product - increment))
                      + std::fma(row[i], x[i], -product);
        sum = next;
    }
    return sum + correction;
}

VectorXd AccurateGradient(const MatrixXd& a, const VectorXd& b, const VectorXd& x) {
    VectorXd r(b.size()), g(x.size());
    for (Index i = 0; i < r.size(); ++i) r[i] = AccurateDot(a.row(i), x, -b[i]);
    for (Index i = 0; i < g.size(); ++i) g[i] = AccurateDot(a.col(i), r);
    return g;
}

double Certificate(const MatrixXd& a, const VectorXd& b, const VectorXd& x,
                   const VectorXd& lower, const VectorXd& upper, Index channels) {
    const VectorXd cx = MovesAndChanges(x, channels);
    const VectorXd tolerance = kStrictKkt * (upper - lower).cwiseMax(1.0);
    const double infeasibility = std::max({0.0, (cx - upper - tolerance).maxCoeff(),
                                           (lower - cx - tolerance).maxCoeff()});
    std::vector<Index> upper_rows, lower_rows;
    for (Index i = 0; i < cx.size(); ++i) {
        if (upper[i] - cx[i] <= tolerance[i]) upper_rows.push_back(i);
        if (cx[i] - lower[i] <= tolerance[i]) lower_rows.push_back(i);
    }
    const Index n = x.size();
    const Index nu = static_cast<Index>(upper_rows.size());
    upper_rows.insert(upper_rows.end(), lower_rows.begin(), lower_rows.end());
    const VectorXd g = AccurateGradient(a, b, x);
    double residual = g.norm();
    if (!upper_rows.empty()) {
        MatrixXd normals = ConstraintNormals(upper_rows, n, channels);
        normals.leftCols(nu) *= -1.0;
        const VectorXd multipliers = SolveEaNonnegativeLeastSquares(normals, g);
        residual = (normals * multipliers - g).norm();
    }
    const double scale = std::max({1.0, (a.transpose() * b).norm(), (a.transpose() * (a * x)).norm()});
    return std::max(infeasibility, residual / scale);
}

VectorXd RefineStep(const MatrixXd& az, const VectorXd& gradient) {
    const Index n = az.cols();
    const MatrixXd r = az.householderQr().matrixQR().topRows(n).triangularView<Eigen::Upper>();
    if (r.diagonal().cwiseAbs().minCoeff() > kEpsilon * r.norm()) {
        const VectorXd y = r.transpose().triangularView<Eigen::Lower>().solve(-gradient);
        return r.triangularView<Eigen::Upper>().solve(y);
    }
    Eigen::JacobiSVD<MatrixXd> svd(r, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const VectorXd y = svd.transpose().solve(-gradient);
    return svd.solve(y);
}

}  // namespace

bool EaQpResult::accepted() const {
    return std::isfinite(cost) && x.allFinite() && kkt <= kApproximateKkt;
}

EaQpResult SolveEaRateQp(const MatrixXd& a, const VectorXd& b, const VectorXd& lower,
                         const VectorXd& upper, const VectorXd& rate_lower,
                         const VectorXd& rate_upper, const VectorXd& start, int channels) {
    const Index n = a.cols(), m = 2 * n;
    VectorXd l(m), u(m);
    l << lower, rate_lower;
    u << upper, rate_upper;
    const VectorXd span = (u - l).cwiseMax(1.0);
    const VectorXd x0 = start.cwiseMax(lower).cwiseMin(upper);
    VectorXd x = x0, cx = MovesAndChanges(x, channels);
    Face face(m);
    auto initial_face = [&] {
        for (Index i = 0; i < m; ++i) {
            const double tolerance = 1e-10 * span[i];
            if (u[i] - cx[i] <= tolerance) face[i] = 1;
            else if (cx[i] - l[i] <= tolerance) face[i] = -1;
            else face[i] = 0;
        }
    };
    initial_face();

    Eigen::HouseholderQR<MatrixXd> qr(a);
    const MatrixXd r = qr.matrixQR().topRows(n).triangularView<Eigen::Upper>();
    const MatrixXd qt = (qr.householderQ() * MatrixXd::Identity(a.rows(), n)).transpose();
    const MatrixXd absolute_a = a.cwiseAbs();
    const double base_scale = std::max(1.0, (a.transpose() * b).norm());
    VectorXd best = x;
    double best_cost = (a * x - b).squaredNorm();
    std::vector<bool> locked(m);
    Index last_dropped = -1;
    std::map<Face, int> refinements;
    std::set<Face> seen;
    bool bland = false, restarted = false, stationary = false;

    for (int iter = 0; iter < 5000; ++iter) {
        std::vector<Index> rows;
        for (Index i = 0; i < m; ++i)
            if (face[i]) rows.push_back(i);
        const auto z = FreeDirections(face, n, channels);
        const VectorXd ax = a * x;
        VectorXd d = VectorXd::Zero(n);
        if (z.cols() > 0) {
            const MatrixXd rz = r * z;
            d = z * rz.colPivHouseholderQr().solve(qt * (b - ax));
        }

        if (d.norm() <= 1e-12 * std::max(1.0, x.norm())) {
            const MatrixXd normals = ConstraintNormals(rows, n, channels);
            const double scale = std::max(base_scale, (a.transpose() * ax).norm());
            const VectorXd err = absolute_a.transpose() * (absolute_a * x.cwiseAbs() + b.cwiseAbs());
            const double margin =
                1e3 * kEpsilon * static_cast<double>(a.rows() + n + 3) * err.norm() / scale;
            Eigen::CompleteOrthogonalDecomposition<MatrixXd> normal_solver;
            if (!rows.empty()) normal_solver.compute(normals);
            VectorXd lambda, wrong;
            Index drop = -1;
            auto find_drop = [&](const VectorXd& g, double threshold) {
                if (rows.empty()) return;
                lambda = normal_solver.solve(g);
                wrong = lambda;
                for (Index j = 0; j < wrong.size(); ++j) {
                    wrong[j] = std::max(0.0, face[rows[j]] * wrong[j] / scale);
                    if (!locked[rows[j]] && wrong[j] > threshold) {
                        drop = j;
                        threshold = wrong[j];
                    }
                }
            };
            find_drop(a.transpose() * (ax - b), kStrictKkt + margin);
            bool refined = false;
            if (drop < 0) {
                const VectorXd g = AccurateGradient(a, b, x);
                const VectorXd pg = z.transpose() * g;
                if (z.cols() && pg.norm() > kStrictKkt * scale && refinements[face] < 2) {
                    d = z * RefineStep(a * z, pg);
                    ++refinements[face];
                    refined = (x + d != x);
                }
                if (!refined) {
                    find_drop(g, kStrictKkt);
                    if (drop < 0) {
                        // Ignore the sign restriction only to classify the working-face
                        // minimizer. The independent nonnegative fit certifies the return.
                        double residual = g.norm() / scale;
                        if (!rows.empty()) {
                            residual = std::max((normals * lambda - g).norm() / scale, wrong.maxCoeff());
                        }
                        stationary = residual <= kApproximateKkt;
                        break;
                    }
                }
            }
            if (!refined) {
                if (!seen.insert(face).second) {
                    if (!bland) {
                        bland = true;
                    } else if (!restarted) {
                        restarted = true;
                        bland = false;
                        x = x0;
                        cx = MovesAndChanges(x, channels);
                        initial_face();
                        seen.clear();
                        continue;
                    } else {
                        break;
                    }
                    seen.clear();
                    seen.insert(face);
                }
                if (bland) {
                    for (Index j = 0; j < wrong.size(); ++j) {
                        if (!locked[rows[j]] && wrong[j] > kStrictKkt) {
                            drop = j;
                            break;
                        }
                    }
                }
                last_dropped = rows[drop];
                face[last_dropped] = 0;
                continue;
            }
        }

        const VectorXd cd = MovesAndChanges(d, channels);
        VectorXd ratios = VectorXd::Constant(m, std::numeric_limits<double>::infinity());
        for (Index i = 0; i < m; ++i) {
            if (face[i] == 0 && std::abs(cd[i]) > 1e-14 * span[i]) {
                const double bound = cd[i] > 0.0 ? u[i] : l[i];
                ratios[i] = std::max(0.0, (bound - cx[i]) / cd[i]);
            }
        }
        const double min_ratio = ratios.minCoeff();
        const double alpha = min_ratio < 1.0 - 1e-15 ? min_ratio : 1.0;
        x += alpha * d;
        if (alpha < 1.0) {
            Index row = 0;
            while (ratios[row] > alpha + 1e-15) ++row;
            face[row] = cd[row] > 0 ? 1 : -1;
            if (row < n) x[row] = face[row] > 0 ? u[row] : l[row];
            if (alpha <= 1e-14 && row == last_dropped) locked[row] = true;
        }
        last_dropped = -1;
        x = x.cwiseMax(lower).cwiseMin(upper);
        cx = MovesAndChanges(x, channels);
        const double cost = (a * x - b).squaredNorm();
        if (cost < best_cost) {
            best_cost = cost;
            best = x;
            if (alpha > 1e-14) std::fill(locked.begin(), locked.end(), false);
        }
    }
    if (!stationary) x = best;
    return {x, (a * x - b).squaredNorm(), Certificate(a, b, x, l, u, channels)};
}

}  // namespace orvd::control::internal
