#pragma once

#include <Eigen/Core>

namespace orvd::control::internal {

struct EaQpResult {
    Eigen::VectorXd x;
    double cost;
    double kkt;
    [[nodiscard]] bool accepted() const;
};

// Constrain each move and its change from the preceding move of the same channel.
// The first move's change bounds already include the previous applied command.
EaQpResult SolveEaRateQp(const Eigen::MatrixXd& a, const Eigen::VectorXd& b,
                         const Eigen::VectorXd& lower, const Eigen::VectorXd& upper,
                         const Eigen::VectorXd& rate_lower, const Eigen::VectorXd& rate_upper,
                         const Eigen::VectorXd& start, int channels = 6);

Eigen::VectorXd SolveEaBoxLeastSquares(const Eigen::MatrixXd& a, const Eigen::VectorXd& b,
                                       const Eigen::VectorXd& lower, const Eigen::VectorXd& upper);
Eigen::VectorXd SolveEaNonnegativeLeastSquares(const Eigen::MatrixXd& a, const Eigen::VectorXd& b);

}  // namespace orvd::control::internal
