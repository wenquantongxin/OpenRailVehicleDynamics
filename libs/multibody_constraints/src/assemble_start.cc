#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <utility>

#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_constraints/multibody_constraints.h"

namespace orvd::multibody_constraints {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::RigidBodyHandle;

// In metres or radians. Numbers stated to four decimals pass for exact ones.
constexpr double kLargestUnaskedChange = 1e-4;
// In metres or radians per second.
constexpr double kLargestUnaskedVelocityChange = 1e-3;

}  // namespace

StartCorrection MultibodyConstraints::AssemblePositions(MultibodyEvaluationContext& context,
                                                        ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace);
    const VectorXd stated = context.generalized_positions();
    const VectorXd errors = workspace.position_errors_;
    Eigen::Index widest{}, most{};
    const double widest_gap = errors.cwiseAbs().maxCoeff(&widest);
    const bool is_nearly_closed = widest_gap <= kLargestUnaskedChange;

    const std::string open = "multibody constraints: the stated positions leave open " +
                             ListErrors(errors, std::min(kLargestUnaskedChange, 0.5 * widest_gap));
    try {
        ClosePositions(context, workspace);
    } catch (const ConstraintFailure& failure) {
        throw std::invalid_argument(open + ". " + failure.what());
    }
    // Of the numbers that were stated, and of the rotation where they are a quaternion.
    const VectorXd position_changes = context.generalized_positions() - stated;
    VectorXd changes(model_->num_generalized_velocities());
    model_->MapGeneralizedPositionDerivativesToVelocities(context, position_changes, &changes);
    for (const auto& block : model_->coordinate_blocks())
        if (block.kind == multibody_model::MechanicalCoordinateKind::kBallRpy)
            changes.segment<3>(block.velocities.start()) =
                position_changes.segment<3>(block.positions.start());
    const double largest_change = changes.cwiseAbs().maxCoeff(&most);
    if (!is_nearly_closed || !(largest_change <= kLargestUnaskedChange))
        throw std::invalid_argument(
            std::format("{}. Closing would change {} by {:.2e}. Without being asked for, gaps and "
                        "changes are taken for rounding up to {:.0e} m or rad",
                        open, NameVelocity(most), changes[most], kLargestUnaskedChange));
    // Where the motion starts, not where it was stated to: next to a singular position the two
    // can differ in what they allow.
    RequireIndependentEquations(context, workspace);
    return {equation_names_[static_cast<std::size_t>(widest)], widest_gap, NameVelocity(most),
            changes[most]};
}

StartCorrection MultibodyConstraints::AssembleVelocities(std::span<const CoordinateOwner> followers,
                                                         MultibodyEvaluationContext& context,
                                                         ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace);
    FactorResponse(context, workspace);
    const VectorXd stated = context.generalized_velocities();
    const VectorXd errors = workspace.velocity_jacobian_ * stated;
    VectorXd velocities = stated;

    std::vector<int> following, others, all;
    for (const auto& block : model_->coordinate_blocks()) {
        auto& group = std::ranges::contains(followers, block.owner) ? following : others;
        for (int i = 0; i < block.velocities.size(); ++i) {
            group.push_back(block.velocities.start() + i);
            all.push_back(block.velocities.start() + i);
        }
    }

    // Every equation is measured by how its frames can move against one another. Some of the
    // velocities are changed until combinations of the equations hold.
    const MatrixXd jacobian =
        workspace.largest_row_sizes_.cwiseInverse().asDiagonal() * workspace.velocity_jacobian_;
    const auto change = [&](const std::vector<int>& chosen, const MatrixXd& combinations) {
        const MatrixXd rows = combinations * jacobian;
        for (int pass = 0; pass < 2; ++pass) {
            const VectorXd error = rows * velocities;
            const VectorXd rounding = 1e-12 * (rows.cwiseAbs() * velocities.cwiseAbs());
            if ((error.array().abs() <= rounding.array()).all()) return;
            const Eigen::LLT<MatrixXd> mass(workspace.mass_matrix_(chosen, chosen));
            MatrixXd weighted = rows(Eigen::all, chosen);
            mass.matrixU().solveInPlace<Eigen::OnTheRight>(weighted);
            VectorXd least = weighted.completeOrthogonalDecomposition().solve(-error);
            mass.matrixU().solveInPlace(least);
            velocities(chosen) += least;
        }
    };
    // The others first, for what no follower reaches, then the followers. Where these were spared
    // from running off, their change leaves a little for all. How the equations are stated does not
    // matter.
    const MatrixXd every_equation = MatrixXd::Identity(equation_count(), equation_count());
    MatrixXd not_reached = every_equation;
    if (following.empty()) {
        change(others, not_reached);
    } else {
        const Eigen::JacobiSVD<MatrixXd> reach(jacobian(Eigen::all, following),
                                               Eigen::ComputeFullU);
        const auto count = (reach.singularValues().array() > 1e-6).count();
        not_reached = reach.matrixU().rightCols(equation_count() - count).transpose();
        if (!others.empty()) change(others, not_reached);
        change(following, reach.matrixU().leftCols(count).transpose());
        change(all, every_equation);
    }

    const VectorXd changes = velocities - stated;
    for (const int index : others)
        if (!(std::abs(changes[index]) <= kLargestUnaskedVelocityChange)) {
            const VectorXd& sizes = workspace.largest_row_sizes_;
            const VectorXd left = sizes.cwiseProduct(
                not_reached.transpose() * (not_reached * errors.cwiseQuotient(sizes)));
            throw std::invalid_argument(std::format(
                "multibody constraints: the stated velocities contradict {}. To fit, {} would have "
                "to change by {:.2e} m/s or rad/s; let other velocities follow, or state ones that "
                "fit",
                ListErrors(left, 0.5 * left.lpNorm<Eigen::Infinity>()), NameVelocity(index),
                changes[index]));
        }
    model_->SetGeneralizedVelocities(&context, velocities);

    Eigen::Index furthest{}, most{};
    const double error = errors.cwiseAbs().maxCoeff(&furthest);
    changes.cwiseAbs().maxCoeff(&most);
    return {equation_names_[static_cast<std::size_t>(furthest)], error, NameVelocity(most),
            changes[most]};
}

std::string MultibodyConstraints::NameEquations(const VectorXd& combination) const {
    std::string text;
    for (Eigen::Index row = 0; row < combination.size(); ++row)
        if (std::abs(combination[row]) >= 0.5 * combination.lpNorm<Eigen::Infinity>())
            text += std::format("{}'{}'", text.empty() ? "" : ", ",
                                equation_names_[static_cast<std::size_t>(row)]);
    return text;
}

std::string MultibodyConstraints::ListErrors(const VectorXd& errors, double limit) const {
    std::string text;
    for (Eigen::Index row = 0; row < errors.size(); ++row)
        if (!(std::abs(errors[row]) <= limit))
            text +=
                std::format("{}'{}' by {:.2e}", text.empty() ? "" : ", ",
                            equation_names_[static_cast<std::size_t>(row)], std::abs(errors[row]));
    return text;
}

std::string MultibodyConstraints::NameVelocity(Eigen::Index velocity_index) const {
    using enum multibody_model::MechanicalCoordinateKind;
    for (const auto& block : model_->coordinate_blocks()) {
        const auto component = velocity_index - block.velocities.start();
        if (component < 0 || component >= block.velocities.size()) continue;
        const std::string axis(1, "xyz"[component]);
        switch (block.kind) {
            case kRevolute:
            case kPrismatic:
                return std::format("joint '{}'",
                                   model_->GetJointName(std::get<multibody_model::JointHandle>(
                                       block.owner)));
            case kBallRpy:
                return std::format("joint '{}' about {}",
                                   model_->GetJointName(std::get<multibody_model::JointHandle>(
                                       block.owner)),
                                   axis);
            case kFreeQuaternion:
            case kFreeTranslation:
                return std::format("body '{}' {} {}",
                                   model_->GetRigidBodyName(std::get<RigidBodyHandle>(block.owner)),
                                   block.kind == kFreeQuaternion ? "about" : "along", axis);
        }
    }
    std::unreachable();
}

}  // namespace orvd::multibody_constraints
