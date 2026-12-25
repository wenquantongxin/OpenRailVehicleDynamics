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

void MultibodyConstraints::RequireIndependentEquations(const MultibodyEvaluationContext& context,
                                                       ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace);
    const int velocity_count = model_->num_generalized_velocities();

    // Every body counts by its spin and by its velocity at the points where it is held, or at its
    // own origin where it is not.
    MatrixXd squared_speeds = MatrixXd::Zero(velocity_count, velocity_count);
    for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index) {
        const RigidBodyHandle body = model_->GetRigidBody(body_index);
        const auto pose = model_->CalcPoseInWorld(context, body);
        std::vector<Vector3d> points;
        for (const ResolvedConstraint& constraint : constraints_)
            if (constraint.first.body_index == body_index ||
                constraint.second.body_index == body_index)
                points.push_back(
                    model_->CalcPoseInWorld(context, constraint.stated.second_frame).translation());
        if (points.empty()) points.push_back(pose.translation());
        for (const Vector3d& point : points) {
            model_->CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
                context, body, pose.rotation().transpose() * (point - pose.translation()),
                &workspace.angular_jacobian_, &workspace.point_jacobian_);
            squared_speeds +=
                (workspace.angular_jacobian_.transpose() * workspace.angular_jacobian_ +
                 workspace.point_jacobian_.transpose() * workspace.point_jacobian_) /
                static_cast<double>(points.size());
        }
    }
    auto& start = workspace.start_;
    start.squared_speeds.compute(squared_speeds);

    const auto calc_scale = [&](MatrixXd motion) {
        start.squared_speeds.matrixU().solveInPlace<Eigen::OnTheRight>(motion);
        const double fastest = motion.jacobiSvd().singularValues()[0];
        return fastest > 1e-8 ? 1.0 / fastest : 1.0;  // The joints keep the frames together.
    };
    start.equation_scales.resize(equation_count());
    for (const ResolvedConstraint& constraint : constraints_) {
        CalcRelativeJacobians(
            context, constraint,
            model_->CalcPoseInWorld(context, constraint.stated.second_frame).translation(),
            workspace);
        auto scales = start.equation_scales.segment(constraint.first_row, constraint.row_count);
        scales.head(constraint.translation_count)
            .setConstant(calc_scale(workspace.relative_point_jacobian_));
        scales.tail(constraint.row_count - constraint.translation_count)
            .setConstant(calc_scale(workspace.relative_angular_jacobian_));
    }

    // Equations that repeat others leave singular values of zero, or of the gap over the length of
    // the parts. Long chains have small ones too, but no sudden drop.
    const Eigen::JacobiSVD<MatrixXd> decomposition(
        MeasureJacobian(workspace).transpose(), Eigen::ComputeFullV);
    const VectorXd& values = decomposition.singularValues();
    double before = 1.0;
    for (Eigen::Index i = 0; i < equation_count(); ++i) {
        const double value = i < values.size() ? values[i] : 0.0;
        if (!(value > 1e-8) || (value < 1e-3 && value < 0.01 * before))
            throw std::invalid_argument(std::format(
                "multibody constraints: {} say no more than other equations and the joints do. "
                "Hold fewer directions, or start away from a dead point",
                NameEquations(
                    decomposition.matrixV().rightCols(equation_count() - i).rowwise().norm())));
        before = value;
    }
    start.weakest = before;
}

void MultibodyConstraints::CloseStateReachedFrom(
    const Eigen::Ref<const VectorXd>& closed_positions, MultibodyEvaluationContext& context,
    ConstraintWorkspace& workspace) const {
    ClosePositions(context, workspace);
    const VectorXd closed = context.generalized_positions();
    const MatrixXd end = MeasureJacobian(workspace);
    if (!(CalcWeakest(end) > kClosestStepEnd * workspace.start_.weakest))
        throw ConstraintFailure("multibody constraints: a step ends next to a singular position");

    // Equations of size one consist of products of up to three directions that turn with bodies.
    // By (3/2 turn)^3 / (9 sqrt(3)) at most they are not what a polynomial of the second degree
    // through both ends and the middle of the step gives. Beside the weakest that has to be small.
    // An estimate: slides that move far in one step add to it, and so do equations that have grown
    // since the start.
    const double turn = CalcLargestTurn(context, closed_positions);
    const auto measure_at = [&](const VectorXd& positions) {
        model_->SetGeneralizedPositions(&context, positions);
        CalcEquations(context, workspace);
        return MeasureJacobian(workspace);
    };
    const MatrixXd middle = measure_at(0.5 * (closed_positions + closed));
    if (!(0.22 * turn * turn * turn <= 0.4 * CalcWeakest(middle)))
        throw ConstraintFailure("multibody constraints: a step turns a body too far");

    // In terms of the equations in the middle, J J_middle^+ is I there and I + E at either end. On
    // the way the polynomial gives I and parts of both E that add up to no more than one. So the
    // equations stay independent if some norm of both E is well below one. Here it is the largest
    // sum over a row of |E_ij| w_j / w_i. Weights w > 0 that keep it below the limit exist just
    // when this solution is positive.
    constexpr double kLargestChange = 0.5;
    const Eigen::LLT<MatrixXd> squares(middle * middle.transpose());
    const auto calc_change = [&](const MatrixXd& there) -> MatrixXd {
        return squares.solve(middle * (there - middle).transpose()).cwiseAbs().transpose();
    };
    const MatrixXd change = calc_change(measure_at(closed_positions)).cwiseMax(calc_change(end));
    const Eigen::Index count = equation_count();
    const VectorXd weights = (kLargestChange * MatrixXd::Identity(count, count) - change)
                                 .partialPivLu()
                                 .solve(VectorXd::Ones(count));
    if (squares.info() != Eigen::Success || !(weights.array() > 0.0).all())
        throw ConstraintFailure("multibody constraints: a step may pass a singular position");

    model_->SetGeneralizedPositions(&context, closed);
    CloseVelocities(context, workspace);
}

double MultibodyConstraints::CalcLargestTurn(MultibodyEvaluationContext& context,
                                             const Eigen::Ref<const VectorXd>& from) const {
    const VectorXd velocities = context.generalized_velocities();
    VectorXd way(velocities.size());
    model_->MapGeneralizedPositionDerivativesToVelocities(
        context, context.generalized_positions() - from, &way);
    // Bodies that take the way in a second turn at this rate.
    model_->SetGeneralizedVelocities(&context, way);
    double largest = 0.0;
    for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index)
        largest = std::max(largest,
                           model_
                               ->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
                                   context, model_->GetRigidBody(body_index))
                               .angular_velocity_radians_per_second()
                               .norm());
    model_->SetGeneralizedVelocities(&context, velocities);
    return largest;
}

std::optional<std::string> MultibodyConstraints::DescribeSingularPosition(
    const MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace);
    const MatrixXd rows = MeasureJacobian(workspace);
    const Eigen::SelfAdjointEigenSolver<MatrixXd> squares(rows * rows.transpose());
    if (squares.eigenvalues()[0] > std::pow(kNearSingularPosition * workspace.start_.weakest, 2))
        return std::nullopt;
    return std::format(
        "the mechanism has come next to a singular position, where {} stop being independent and "
        "it could go on in more than one way",
        NameEquations(squares.eigenvectors().col(0)));
}

MatrixXd MultibodyConstraints::MeasureJacobian(const ConstraintWorkspace& workspace) {
    const auto& start = workspace.start_;
    MatrixXd rows = start.equation_scales.asDiagonal() * workspace.velocity_jacobian_;
    start.squared_speeds.matrixU().solveInPlace<Eigen::OnTheRight>(rows);
    return rows;
}

}  // namespace orvd::multibody_constraints
