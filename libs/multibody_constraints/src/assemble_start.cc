#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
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

// Changes of the velocities, or of the positions as velocities count them, with the three of a
// body that turns freely replaced by their length. Its turning and its spin are stated about its
// own axes, the model's are the world's: what is rounding must not depend on the axes.
VectorXd WithTurningByLength(const multibody_model::MultibodyModel& model, VectorXd changes) {
    for (const auto& block : model.coordinate_blocks())
        if (block.kind == multibody_model::MechanicalCoordinateKind::kFreeQuaternion) {
            auto turning = changes.segment<3>(block.velocities.start());
            turning.setConstant(turning.norm());
        }
    return changes;
}

// The velocities of those that follow, of the others and of all, each in the order of the model.
struct VelocitiesByFollowing {
    std::vector<int> following, others, all;
};

VelocitiesByFollowing SplitVelocities(const multibody_model::MultibodyModel& model,
                                      std::span<const CoordinateOwner> followers) {
    VelocitiesByFollowing velocities;
    for (const auto& block : model.coordinate_blocks()) {
        auto& group = std::ranges::contains(followers, block.owner) ? velocities.following
                                                                    : velocities.others;
        for (int i = 0; i < block.velocities.size(); ++i) {
            group.push_back(block.velocities.start() + i);
            velocities.all.push_back(block.velocities.start() + i);
        }
    }
    return velocities;
}

}  // namespace

bool MultibodyConstraints::CloseByFollowers(const std::vector<int>& following,
                                            MultibodyEvaluationContext& context,
                                            ConstraintWorkspace& workspace) const {
    // In metres or radians.
    constexpr double kLongestStep = 0.1;
    constexpr int kMostSteps = 400;
    constexpr int kMostHalvings = 30;
    const auto is_closed = [&workspace] {
        return (workspace.position_errors_.array().abs() <= workspace.rounding_errors_.array())
            .all();
    };
    double largest_before = std::numeric_limits<double>::infinity();
    CalcEquations(context, workspace, Purpose::kAssembling);
    for (int step = 0;; ++step) {
        const double largest = workspace.position_errors_.lpNorm<Eigen::Infinity>();
        if (is_closed() && (largest <= 1e-15 || largest > 0.1 * largest_before)) return true;
        if (step == kMostSteps) return false;
        largest_before = largest;
        const double open = workspace.position_errors_.norm();

        model_->CalcGeneralizedMassMatrix(context, workspace.mass_matrix_);
        const Eigen::LLT<MatrixXd> mass(workspace.mass_matrix_(following, following));
        RequireFactored(mass.info());
        MatrixXd weighted = workspace.velocity_jacobian_(Eigen::all, following);
        mass.matrixU().solveInPlace<Eigen::OnTheRight>(weighted);
        VectorXd change =
            weighted.completeOrthogonalDecomposition().solve(-workspace.position_errors_);
        mass.matrixU().solveInPlace(change);
        const double longest = change.lpNorm<Eigen::Infinity>();
        if (longest > kLongestStep) change *= kLongestStep / longest;

        // Next to where the followers turn back, a whole step overshoots. It is halved until the
        // equations are less open than before.
        const VectorXd before = context.generalized_positions();
        bool is_less_open = false;
        for (int halving = 0; halving < kMostHalvings && !is_less_open; ++halving) {
            model_->SetGeneralizedPositions(&context, before);
            workspace.velocity_change_.setZero();
            workspace.velocity_change_(following) = change;
            MovePositions(context, workspace);
            change *= 0.5;
            try {
                CalcEquations(context, workspace, Purpose::kAssembling);
            } catch (const StartOffConstraints&) {
                // The trial alone can put two ends on top of one another.
                continue;
            }
            is_less_open = workspace.position_errors_.norm() < open;
        }
        if (!is_less_open) {
            model_->SetGeneralizedPositions(&context, before);
            CalcEquations(context, workspace, Purpose::kAssembling);
            return is_closed();
        }
    }
}

StartCorrection MultibodyConstraints::AssemblePositions(std::span<const CoordinateOwner> followers,
                                                        MultibodyEvaluationContext& context,
                                                        ConstraintWorkspace& workspace) const {
    workspace.start_.reset();
    CalcEquations(context, workspace, Purpose::kAssembling);
    const VectorXd stated = context.generalized_positions();
    Eigen::Index widest{}, most{};
    const double widest_gap = workspace.position_errors_.cwiseAbs().maxCoeff(&widest);
    const VelocitiesByFollowing velocities = SplitVelocities(*model_, followers);

    // What the followers leave open is for all to close, and has to be rounding.
    bool is_closed = !velocities.following.empty() &&
                     CloseByFollowers(velocities.following, context, workspace);
    const bool followers_closed = is_closed;
    const VectorXd errors = workspace.position_errors_;
    const double left_open = errors.lpNorm<Eigen::Infinity>();
    const auto open = [&] {
        return std::format("{} leave open {}",
                           velocities.following.empty() ? "the stated positions"
                                                        : "the positions that the followers reach",
                           ListErrors(errors, std::min(kLargestUnaskedChange, 0.5 * left_open)));
    };
    std::shared_ptr<const IndependenceAtStart> measured;
    if (!followers_closed) {
        // When open, even a loop with a free motion can appear fully constrained. Use an
        // ordinary closure to estimate its count, then repeat from the stated position without
        // correcting along that free motion. A full count needs no second solve or measurement.
        const auto try_close = [&] {
            if (!has_permission_ || left_open <= 1e-15)
                return TryClosePositions(context, workspace, Purpose::kAssembling);
            const VectorXd before = context.generalized_positions();
            bool closed = false;
            try {
                closed = TryClosePositions(context, workspace, Purpose::kAssembling);
            } catch (const ConstraintFailure&) {
                // Exactly repeated rows can already prevent the first step.
            }
            if (!closed) model_->SetGeneralizedPositions(&context, before);
            CalcEquations(context, workspace,
                          closed ? Purpose::kClosing : Purpose::kAssembling);
            measured = MeasureStart(context, workspace);
            if (measured->count == equation_count()) return closed;
            model_->SetGeneralizedPositions(&context, before);
            ConstraintWorkspace trial(*this);
            trial.start_ = std::move(measured);
            return TryClosePositions(context, trial, Purpose::kAssembling);
        };
        try {
            is_closed = try_close();
        } catch (const ConstraintFailure& failure) {
            throw std::invalid_argument(std::format("{} ({})", failure.what(), open()));
        }
        if (!is_closed)
            throw StartOffConstraints("multibody constraints: " + open() +
                                      ", and no closed position was found nearby");
    }
    // Of the numbers that were stated, and of the rotation where they are a quaternion.
    const VectorXd position_changes = context.generalized_positions() - stated;
    VectorXd changes(model_->num_generalized_velocities());
    model_->MapGeneralizedPositionDerivativesToVelocities(context, position_changes, &changes);
    for (const auto& block : model_->coordinate_blocks())
        if (block.kind == multibody_model::MechanicalCoordinateKind::kBallRpy)
            changes.segment<3>(block.velocities.start()) =
                position_changes.segment<3>(block.positions.start());
    changes = WithTurningByLength(*model_, std::move(changes));
    changes.cwiseAbs().maxCoeff(&most);
    if (!followers_closed && !velocities.others.empty()) {
        Eigen::Index most_of_others{};
        const double largest_change =
            changes(velocities.others).cwiseAbs().maxCoeff(&most_of_others);
        const int changed = velocities.others[static_cast<std::size_t>(most_of_others)];
        if (!(left_open <= kLargestUnaskedChange) || !(largest_change <= kLargestUnaskedChange))
            throw StartOffConstraints(
                velocities.following.empty()
                    ? std::format("{}. Closing would change {} by {:.2e}. Without being asked "
                                  "for, gaps and changes are taken for rounding up to {:.0e} m "
                                  "or rad",
                                  "multibody constraints: " + open(), NameVelocity(changed),
                                  changes[changed], kLargestUnaskedChange)
                    : std::format("{}. One way to close from there would change {} by {:.2e}; "
                                  "what does not follow gives way to rounding alone, up to "
                                  "{:.0e} m or rad",
                                  "multibody constraints: " + open(), NameVelocity(changed),
                                  changes[changed], kLargestUnaskedChange));
    }
    // Where the motion starts, not where it was stated to: next to a singular position the two
    // can differ in what they allow.
    if (measured)
        EstablishStart(context, workspace, std::move(measured));
    else
        RequireIndependentEquations(context, workspace);
    return {equation_names_[static_cast<std::size_t>(widest)], widest_gap, NameVelocity(most),
            changes[most]};
}

StartCorrection MultibodyConstraints::AssembleVelocities(std::span<const CoordinateOwner> followers,
                                                         MultibodyEvaluationContext& context,
                                                         ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace, Purpose::kClosing);
    const auto* directions = FactorResponse(context, workspace, true);
    model_->CalcGeneralizedMassMatrix(context, workspace.mass_matrix_);
    const VectorXd stated = context.generalized_velocities();
    const VectorXd errors = workspace.velocity_jacobian_ * stated;
    VectorXd velocities = stated;
    const auto [following, others, all] = SplitVelocities(*model_, followers);

    // With repetitions use an orthonormal basis of the row space: repeating a row must
    // not magnify what a follower can do. Otherwise keep the scale of each equation.
    MatrixXd jacobian;
    if (!workspace.reduced()) {
        jacobian =
            workspace.largest_row_sizes_.cwiseInverse().asDiagonal() * workspace.velocity_jacobian_;
    } else if (workspace.start_->count == 0) {
        jacobian.resize(0, stated.size());
    } else {
        const MatrixXd columns = workspace.velocity_jacobian_.transpose() * workspace.combinations_;
        jacobian = (columns.householderQr().householderQ() *
                    MatrixXd::Identity(columns.rows(), columns.cols())).transpose();
    }
    const auto change = [&](const std::vector<int>& chosen, const MatrixXd& combinations) {
        const MatrixXd rows = combinations * jacobian;
        for (int pass = 0; pass < 2; ++pass) {
            const VectorXd error = rows * velocities;
            const VectorXd rounding = 1e-12 * (rows.cwiseAbs() * velocities.cwiseAbs());
            if ((error.array().abs() <= rounding.array()).all()) return;
            const Eigen::LLT<MatrixXd> mass(workspace.mass_matrix_(chosen, chosen));
            RequireFactored(mass.info());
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
    const MatrixXd every_equation = MatrixXd::Identity(jacobian.rows(), jacobian.rows());
    MatrixXd not_reached = every_equation;
    if (following.empty() || jacobian.rows() == 0) {
        change(others, not_reached);
    } else {
        const Eigen::JacobiSVD<MatrixXd> reach(jacobian(Eigen::all, following),
                                               Eigen::ComputeFullU);
        const auto count = (reach.singularValues().array() > 1e-6).count();
        not_reached = reach.matrixU().rightCols(jacobian.rows() - count).transpose();
        if (!others.empty()) change(others, not_reached);
        change(following, reach.matrixU().leftCols(count).transpose());
        change(all, every_equation);
    }

    const VectorXd changes = WithTurningByLength(*model_, velocities - stated);
    for (const int index : others)
        if (!(std::abs(changes[index]) <= kLargestUnaskedVelocityChange)) {
            VectorXd left;
            if (workspace.reduced()) {
                const MatrixXd rows = not_reached * jacobian;
                left = workspace.velocity_jacobian_ * (rows.transpose() * (rows * stated));
            } else {
                const VectorXd& sizes = workspace.largest_row_sizes_;
                left = sizes.cwiseProduct(
                    not_reached.transpose() * (not_reached * errors.cwiseQuotient(sizes)));
            }
            throw StartOffConstraints(std::format(
                "multibody constraints: the stated velocities contradict {}. To fit, {} would have "
                "to change by {:.2e} m/s or rad/s; let other velocities follow, or state ones that "
                "fit",
                ListErrors(left, 0.5 * left.lpNorm<Eigen::Infinity>()), NameVelocity(index),
                changes[index]));
        }
    model_->SetGeneralizedVelocities(&context, velocities);
    if (directions) {
        try {
            RequireCompatibleMotion(context, workspace, *directions);
        } catch (const ConstraintFailure& failure) {
            throw StartOffConstraints(failure.what());
        }
    }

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
            case kFreeTranslation: {
                const auto& body = model_->GetRigidBodyName(std::get<RigidBodyHandle>(block.owner));
                return block.kind == kFreeQuaternion
                           ? std::format("the turning of body '{}'", body)
                           : std::format("body '{}' along {}", body, axis);
            }
        }
    }
    std::unreachable();
}

}  // namespace orvd::multibody_constraints
