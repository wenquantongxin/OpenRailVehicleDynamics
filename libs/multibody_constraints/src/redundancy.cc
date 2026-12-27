#include "orvd/multibody_constraints/multibody_constraints.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

namespace orvd::multibody_constraints {

using Eigen::MatrixXd;
using Eigen::VectorXd;
using multibody_model::MultibodyEvaluationContext;

// A = S J L0^-T. Even a slight opening can separate equations that coincide when closed.
// At trial positions we need a clear gap. At a closed position the discarded directions
// must also vanish, allowing for the closing tolerance and roundoff in the decomposition.
void MultibodyConstraints::RequireSeparation(const VectorXd& values, const MatrixXd& directions,
                                             int count, bool closed) const {
    const double noise = 64.0 * std::numeric_limits<double>::epsilon() *
                         static_cast<double>(values.size()) * values[0];
    const double zero = std::clamp(noise, 1e-12, 1e-8);
    const double discarded = count < values.size() ? values[count] : 0.0;
    if (count && !(values[count - 1] > zero))
        throw ConstraintFailure(std::format(
            "multibody constraints: at this position the number of independent directions "
            "held by {} has decreased. Check the geometry or start away from a singular position",
            NameEquations(directions.col(count - 1))));
    if ((count && !(discarded < 0.1 * values[count - 1])) ||
        ((closed || count == 0) && !(discarded <= zero)))
        throw ConstraintFailure(std::format(
            "multibody constraints: at this position the number of independent directions "
            "held by {} is unclear. Check for nearly repeated constraints or start farther "
            "from a singular position",
            NameEquations(directions.col(count))));
}

// N spans the left null space of A. A row participates in a dependence exactly when
// its row of N is nonzero. In particular, a small share beside a large permitted one
// must still name the declaration that lacks permission.
void MultibodyConstraints::RequirePermission(const MatrixXd& directions, int count) const {
    const auto discarded = directions.rightCols(equation_count() - count);
    for (const auto& constraint : constraints_) {
        if (constraint.may_be_redundant) continue;
        const auto [first, size] = constraint.rows;
        for (int row = first; row < first + size; ++row)
            if (!(discarded.row(row).norm() <= 1e-10))
                throw ConstraintFailure(std::format(
                    "multibody constraints: the joints and other equations already enforce '{}'. "
                    "Give this constraint permission to be redundant or hold fewer directions",
                    equation_names_[static_cast<std::size_t>(row)]));
    }
}

const MatrixXd& MultibodyConstraints::EquationDirections(ConstraintWorkspace& workspace,
                                                         bool closed) const {
    const auto& start = *workspace.start_;
    if (start.constant_directions.size()) return start.constant_directions;
    auto& directions = workspace.directions_;
    // Full V of A^T includes all m-r directions even when there are more equations than speeds.
    directions.compute(MeasureJacobian(start, workspace.velocity_jacobian_).transpose(),
                       Eigen::ComputeFullV);
    RequireSeparation(directions.singularValues(), directions.matrixV(), start.count, closed);
    if (closed) RequirePermission(directions.matrixV(), start.count);
    return directions.matrixV();
}

EquationIndependence MultibodyConstraints::ExamineIndependence(
    const MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const {
    const int count = workspace.start_->count;
    const int rows = equation_count();
    if (count == rows) return {count, VectorXd::Zero(rows), MatrixXd(rows, 0)};
    CalcEquations(context, workspace, Purpose::kClosing);
    const auto discarded = EquationDirections(workspace, true).rightCols(rows - count);
    return {count, discarded.rowwise().norm(),
            workspace.start_->equation_scales.asDiagonal() * discarded};
}

// With q closed and J v = 0, accelerations can satisfy every row iff N^T S Jdot v = 0.
// Check after fitting the velocities. A difference quotient can change v alone, at the
// same closed q, and violate this condition without saying anything about the motion.
void MultibodyConstraints::RequireCompatibleMotion(const MultibodyEvaluationContext& context,
                                                   ConstraintWorkspace& workspace,
                                                   const MatrixXd& directions, bool probing) const {
    // Only v changed since the decomposition. Keep its basis, but update Jdot v.
    CalcEquations(context, workspace);
    const auto& velocity = context.generalized_velocities();
    const auto& rows = workspace.velocity_jacobian_;
    const VectorXd rates = rows * velocity;
    const VectorXd sizes = rows.cwiseAbs() * velocity.cwiseAbs();
    const auto& start = *workspace.start_;
    const auto discarded = directions.rightCols(equation_count() - start.count);
    const VectorXd bias = start.equation_scales.cwiseProduct(workspace.acceleration_biases_);
    // Express the discrepancy in the original rows, independent of the chosen basis of N.
    // Each projected row can cancel large biases from other rows even if its own bias is zero.
    const MatrixXd projection = discarded * discarded.transpose();
    const VectorXd error = projection * bias;
    const VectorXd terms = projection.cwiseAbs() * bias.cwiseAbs();
    for (int row = 0; row < equation_count(); ++row) {
        // A numerically zero singular value times a large speed can still open a row.
        const bool fits = std::abs(rates[row]) <= 1e-12 * (1.0 + sizes[row]);
        if (fits && std::abs(error[row]) <= 1e-11 * (start.equation_scales[row] + terms[row]))
            continue;
        const auto& name = equation_names_[static_cast<std::size_t>(row)];
        if (probing)
            throw ConstraintFailure(std::format(
                "multibody constraints: a motion allowed at the start cannot continue while "
                "keeping '{}' closed. Start away from this singular position", name));
        if (!fits)
            throw ConstraintFailure(std::format(
                "multibody constraints: after fitting the velocities, '{}' still opens at a "
                "rate of {:.2e} per second. Check the velocities and the nearly repeated "
                "constraints", name, std::abs(rates[row])));
        throw ConstraintFailure(std::format(
            "multibody constraints: no acceleration can keep '{}' closed at the fitted speeds. "
            "Check the starting velocities or start away from a singular position", name));
    }
}

// Repetitions at one position alone can be a singularity. Probe the tangent space in
// the starting metric, including combinations (a mixed second derivative may be the only
// nonzero one). These local tests do not establish a constant count for the whole motion.
void MultibodyConstraints::CheckNearbyPositions(MultibodyEvaluationContext& context,
                                                ConstraintWorkspace& workspace,
                                                const MatrixXd& start_directions) const {
    const auto& start = *workspace.start_;
    const int freedoms = model_->num_generalized_velocities() - start.count;
    if (freedoms == 0) return;
    CalcEquations(context, workspace, Purpose::kClosing);
    // Of all velocities: the motion can also be one that no constraint touches.
    MatrixXd jacobian = start.equation_scales.asDiagonal() * workspace.velocity_jacobian_;
    start.squared_speeds.matrixU().solveInPlace<Eigen::OnTheRight>(jacobian);
    const auto directions = jacobian.jacobiSvd(Eigen::ComputeFullV);
    const MatrixXd tangent =
        start.squared_speeds.matrixU().solve(directions.matrixV().rightCols(freedoms));
    const VectorXd positions = context.generalized_positions();
    const VectorXd velocities = context.generalized_velocities();
    const auto repeated = [&] {
        return NameEquations(start_directions.rightCols(equation_count() - start.count)
                                 .rowwise().norm());
    };
    const auto probe = [&](const VectorXd& direction) {
        model_->SetGeneralizedState(&context, positions, direction);
        RequireCompatibleMotion(context, workspace, start_directions, true);
        for (const double distance : {0.05, 0.005}) {
            model_->SetGeneralizedPositions(&context, positions);
            workspace.velocity_change_ = distance * direction;
            MovePositions(context, workspace);
            const double moved = (context.generalized_positions() - positions).norm();
            try {
                if (!TryClosePositions(context, workspace, Purpose::kClosing)) continue;
            } catch (const ConstraintFailure&) {
                continue;
            }
            if ((context.generalized_positions() - positions).norm() < 0.1 * moved) continue;
            // Classify this closed position from scratch. A successful correction with the
            // candidate count alone cannot show that the same count would be chosen here.
            const auto nearby = MeasureStart(context, workspace);
            if (nearby->count != start.count)
                throw ConstraintFailure(std::format(
                    "multibody constraints: the number of independent directions held by {} "
                    "changes near the start. Start away from this singular position",
                    repeated()));
            const auto& at_neighbour = workspace.directions_;
            RequireSeparation(at_neighbour.singularValues(), at_neighbour.matrixV(), start.count,
                              true);
            RequirePermission(at_neighbour.matrixV(), start.count);
            return;
        }
        throw ConstraintFailure(std::format(
            "multibody constraints: no nearby position could be found that keeps {} closed "
            "along a motion allowed at the start. Try starting farther from a singular position",
            repeated()));
    };
    try {
        for (int i = 0; i < std::min(freedoms, 3); ++i) {
            probe(tangent.col(i));
            probe(-tangent.col(i));
        }
        if (freedoms > 1) {
            probe(tangent.rowwise().sum() / std::sqrt(static_cast<double>(freedoms)));
            const VectorXd weights = VectorXd::LinSpaced(freedoms, -1.0, 1.0);
            probe(tangent * weights.normalized());
        }
    } catch (...) {
        model_->SetGeneralizedState(&context, positions, velocities);
        throw;
    }
    model_->SetGeneralizedState(&context, positions, velocities);
}

}  // namespace orvd::multibody_constraints
