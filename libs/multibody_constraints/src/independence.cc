#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>
#include <vector>

#include "orvd/multibody_constraints/constraint_failure.h"
#include "orvd/multibody_constraints/multibody_constraints.h"

namespace orvd::multibody_constraints {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::RigidBodyHandle;

// Of how independent the equations were at the start of the motion.
constexpr double kClosestStepEnd = 1e-3;
constexpr double kNearSingularPosition = 1e-2;

// How fast the weakest combination of these measured equations changes for bodies of unit speed.
double CalcWeakest(const MatrixXd& rows) {
    const Eigen::SelfAdjointEigenSolver<MatrixXd> squares(rows * rows.transpose(),
                                                          Eigen::EigenvaluesOnly);
    return std::sqrt(std::max(0.0, squares.eigenvalues()[0]));
}

}  // namespace

double ConstraintWorkspace::IndependenceAtStart::EquationScale(MatrixXd motion) const {
    squared_speeds.matrixU().solveInPlace<Eigen::OnTheRight>(motion);
    const double fastest = motion.jacobiSvd().singularValues()[0];
    return fastest > 1e-8 ? 1.0 / fastest : 1.0;
}

std::shared_ptr<const MultibodyConstraints::IndependenceAtStart>
MultibodyConstraints::MeasureStart(const MultibodyEvaluationContext& context,
                                   ConstraintWorkspace& workspace) const {
    const int velocity_count = model_->num_generalized_velocities();

    // Every body counts by its spin and by its velocity at the points where it is held, or at its
    // own origin where it is not.
    MatrixXd squared_speeds = MatrixXd::Zero(velocity_count, velocity_count);
    MatrixXd angular_jacobian(3, velocity_count), point_jacobian(3, velocity_count);
    for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index) {
        const RigidBodyHandle body = model_->GetRigidBody(body_index);
        const auto pose = model_->CalcPoseInWorld(context, body);
        std::vector<Vector3d> points;
        ForEachConstraint([&](const auto& equations, EquationRows) {
            AppendHeldPoints(equations, body_index, context, points);
        });
        if (points.empty()) points.push_back(pose.translation());
        for (const Vector3d& point : points) {
            model_->CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                context, body, pose.rotation().transpose() * (point - pose.translation()),
                &angular_jacobian, &point_jacobian);
            squared_speeds +=
                (angular_jacobian.transpose() * angular_jacobian +
                 point_jacobian.transpose() * point_jacobian) /
                static_cast<double>(points.size());
        }
    }
    auto start = std::make_shared<IndependenceAtStart>();
    start->squared_speeds.compute(squared_speeds);

    start->equation_scales.resize(equation_count());
    ForEachConstraint([&](const auto& equations, EquationRows rows) {
        SetEquationScales(equations, rows, context, workspace, *start);
    });

    // Equations that repeat others leave singular values of zero, or of the gap over the length of
    // the parts. Long chains have small ones too, but no sudden drop.
    workspace.directions_.compute(MeasureJacobian(*start, workspace.velocity_jacobian_).transpose(),
                                  Eigen::ComputeFullV);
    const VectorXd& values = workspace.directions_.singularValues();
    double before = 1.0;
    for (const double value : values) {
        if (!(value > 1e-8) || (value < 1e-3 && value < 0.01 * before)) break;
        ++start->count;
        before = value;
    }
    start->weakest = before;
    if (start->count < equation_count() && coupling_count_ == constraints_.size())
        start->constant_directions = workspace.directions_.matrixV();
    return start;
}

void MultibodyConstraints::RequireIndependentEquations(MultibodyEvaluationContext& context,
                                                       ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace, Purpose::kClosing);
    EstablishStart(context, workspace, MeasureStart(context, workspace));
}

void MultibodyConstraints::EstablishStart(MultibodyEvaluationContext& context,
                                          ConstraintWorkspace& workspace,
                                          std::shared_ptr<const IndependenceAtStart> start) const {
    if (start->count < equation_count()) {
        const auto& directions = workspace.directions_.matrixV();
        if (!has_permission_)
            throw std::invalid_argument(std::format(
                "multibody constraints: {} say no more than other equations and the joints do. "
                "Hold fewer directions, or start away from a singular position. If the "
                "repetition is intentional, select 'Allow redundancy' on the constraints "
                "involved",
                NameEquations(directions.rightCols(equation_count() - start->count)
                                  .rowwise().norm())));
        try {
            RequireSeparation(workspace.directions_.singularValues(), directions, start->count,
                              true);
            RequirePermission(directions, start->count);
            if (coupling_count_ != constraints_.size()) {
                ConstraintWorkspace probe(*this);
                probe.start_ = start;
                CheckNearbyPositions(context, probe, directions);
            }
        } catch (const ConstraintFailure& error) {
            throw std::invalid_argument(error.what());
        }
    }
    workspace.start_ = std::move(start);
}

void MultibodyConstraints::CloseStateReachedFrom(
    const Eigen::Ref<const VectorXd>& closed_positions, MultibodyEvaluationContext& context,
    ConstraintWorkspace& workspace) const {
    ClosePositions(context, workspace);
    // A set of constant rows stays independent along every path once checked at the start.
    if (coupling_count_ == constraints_.size()) {
        FitVelocities(context, workspace);
        return;
    }
    const VectorXd closed = context.generalized_positions();
    const auto& measure = *workspace.start_;
    const bool reduced = workspace.reduced();
    const int count = measure.count;
    const MatrixXd end = MeasureJacobian(measure, workspace.velocity_jacobian_);
    if (count > 0) {
        const double weakest =
            reduced ? end.jacobiSvd().singularValues()[count - 1] : CalcWeakest(end);
        if (!(weakest > kClosestStepEnd * measure.weakest))
            throw ConstraintFailure(
                "multibody constraints: a step ends next to a singular position");
    }
    // While the workspace holds the equations of this position. What follows looks at the way.
    FitVelocities(context, workspace);

    const double turn_remainder = EstimateTurnRemainder(context, closed_positions);
    RecordStepEndLines(context, workspace);
    const MatrixXd middle =
        MeasureJacobianAt(0.5 * (closed_positions + closed), context, workspace);
    Eigen::JacobiSVD<MatrixXd> middle_directions;
    if (reduced) {
        middle_directions.compute(middle, Eigen::ComputeThinU | Eigen::ComputeThinV);
        RequireSeparation(middle_directions.singularValues(), middle_directions.matrixU(), count,
                          false);
        if (count == 0) {
            model_->SetGeneralizedPositions(&context, closed);
            return;
        }
    }
    const double limit = 0.4 * (reduced ? middle_directions.singularValues()[count - 1]
                                        : CalcWeakest(middle));
    if (!(turn_remainder <= limit))
        throw ConstraintFailure("multibody constraints: a step turns a body too far");
    const MatrixXd start = MeasureJacobianAt(closed_positions, context, workspace);
    if (!(EstimateDirectionRemainder(closed_positions, closed, start, middle, end, context,
                                     workspace) <= limit))
        throw ConstraintFailure("multibody constraints: a step turns a line of action too far");

    constexpr double kLargestChange = 0.5;
    bool clear;
    if (reduced) {
        // Fix K at the middle. For A_m = K D V^T, (K^T A_m)^+ = V D^-1. Rotating the
        // basis within a repeated singular subspace cannot change the two-norm of E.
        const auto kept = middle_directions.matrixU().leftCols(count);
        const MatrixXd inverse =
            middle_directions.matrixV().leftCols(count) *
            middle_directions.singularValues().head(count).cwiseInverse().asDiagonal();
        const auto change = [&](const MatrixXd& there) {
            const MatrixXd difference = kept.transpose() * (there - middle) * inverse;
            return difference.jacobiSvd().singularValues()[0];
        };
        clear = change(start) < kLargestChange && change(end) < kLargestChange;
    } else {
        // J J_middle^+ is I in the middle and I + E at either end. Quadratic interpolation
        // combines the two E with absolute weights adding up to at most one. Bound both in
        // the same weighted row norm: positive weights exist iff this solution is positive.
        const Eigen::LLT<MatrixXd> squares(middle * middle.transpose());
        const auto calc_change = [&](const MatrixXd& there) -> MatrixXd {
            return squares.solve(middle * (there - middle).transpose()).cwiseAbs().transpose();
        };
        const MatrixXd change = calc_change(start).cwiseMax(calc_change(end));
        const VectorXd weights = (kLargestChange * MatrixXd::Identity(count, count) - change)
                                     .partialPivLu()
                                     .solve(VectorXd::Ones(count));
        clear = squares.info() == Eigen::Success && (weights.array() > 0.0).all();
    }
    if (!clear)
        throw ConstraintFailure("multibody constraints: a step may pass a singular position");

    model_->SetGeneralizedPositions(&context, closed);
}

std::optional<std::string> MultibodyConstraints::DescribeSingularPosition(
    const MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const {
    if (coupling_count_ == constraints_.size()) return std::nullopt;
    CalcEquations(context, workspace, Purpose::kClosing);
    const auto& start = *workspace.start_;
    if (start.count == 0) return std::nullopt;
    const MatrixXd rows = MeasureJacobian(start, workspace.velocity_jacobian_);
    VectorXd weakest;
    if (workspace.reduced()) {
        const auto directions = rows.jacobiSvd(Eigen::ComputeThinU);
        if (directions.singularValues()[start.count - 1] > kNearSingularPosition * start.weakest)
            return std::nullopt;
        weakest = directions.matrixU().col(start.count - 1);
    } else {
        const Eigen::SelfAdjointEigenSolver<MatrixXd> squares(rows * rows.transpose());
        if (squares.eigenvalues()[0] > std::pow(kNearSingularPosition * start.weakest, 2))
            return std::nullopt;
        weakest = squares.eigenvectors().col(0);
    }
    return std::format(
        "the mechanism has come next to a singular position, where {} stop being independent and "
        "it could go on in more than one way",
        NameEquations(weakest));
}

MatrixXd MultibodyConstraints::MeasureJacobianAt(
    const Eigen::Ref<const VectorXd>& positions, MultibodyEvaluationContext& context,
    ConstraintWorkspace& workspace) const {
    model_->SetGeneralizedPositions(&context, positions);
    CalcEquations(context, workspace, Purpose::kClosing);
    return MeasureJacobian(*workspace.start_, workspace.velocity_jacobian_);
}

// The squared speeds couple no velocities of different trees either.
MatrixXd MultibodyConstraints::MeasureJacobian(const IndependenceAtStart& start,
                                               const MatrixXd& jacobian) const {
    MatrixXd rows(jacobian.rows(), touched_velocity_count_);
    for (const auto& [velocity, count, first] : touched_trees_) {
        auto part = rows.middleCols(first, count);
        part = start.equation_scales.asDiagonal() * jacobian.middleCols(velocity, count);
        start.squared_speeds.matrixLLT().block(velocity, velocity, count, count)
            .triangularView<Eigen::Lower>().transpose().solveInPlace<Eigen::OnTheRight>(part);
    }
    return rows;
}

}  // namespace orvd::multibody_constraints
