#include "orvd/multibody_constraints/multibody_constraints.h"

#include <algorithm>
#include <format>
#include <limits>
#include <stdexcept>
#include <utility>

#include "frame_pair_equations.h"
#include "orvd/multibody_constraints/constraint_failure.h"

namespace orvd::multibody_constraints {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::FrameHandle;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;

ConstraintWorkspace::ConstraintWorkspace(const MultibodyConstraints& constraints)
    : mass_factor_(constraints.model().num_generalized_velocities()),
      orthogonal_(constraints.model().num_generalized_velocities(), constraints.equation_count()) {
    const int position_count = constraints.model().num_generalized_positions();
    const int velocity_count = constraints.model().num_generalized_velocities();
    const int body_count = constraints.model().num_rigid_bodies();
    const int equation_count = constraints.equation_count();
    for (VectorXd* of_equations : {&position_errors_, &acceleration_biases_, &multipliers_,
                                   &rounding_errors_, &largest_row_sizes_, &equation_rates_})
        of_equations->setZero(equation_count);
    velocity_jacobian_.setZero(equation_count, velocity_count);
    zero_velocity_derivatives_.setZero(velocity_count);
    velocity_change_.setZero(velocity_count);
    positions_.setZero(position_count);
    body_angular_accelerations_.setZero(3, body_count);
    body_origin_accelerations_.setZero(3, body_count);
    for (MatrixXd* of_motion : {&angular_jacobian_, &point_jacobian_, &relative_angular_jacobian_,
                                &relative_point_jacobian_})
        of_motion->setZero(3, velocity_count);
    mass_matrix_.setZero(velocity_count, velocity_count);
    weighted_jacobian_.setZero(velocity_count, equation_count);
    weighted_sizes_.setZero(equation_count);
    reflection_products_.setZero(1);
}

MultibodyConstraints::MultibodyConstraints(const MultibodyModel& model,
                                           std::vector<FramePairConstraint> constraints)
    : model_(&model) {
    if (model.num_generalized_velocities() == 0)
        throw std::invalid_argument(
            "multibody constraints: the joints leave no motion for constraints to hold");
    const auto context = model.CreateDefaultContext();
    const auto resolve = [&](FrameHandle frame) {
        ConstraintEnd end;
        if (const auto origin = model.CalcFrameOriginAsBodyFixedPoint(*context, frame)) {
            end.body = origin->body;
            for (int body_index = 0; body_index < model.num_rigid_bodies(); ++body_index)
                if (model.GetRigidBody(body_index) == origin->body) end.body_index = body_index;
        }
        return end;
    };
    for (const FramePairConstraint& constraint : constraints) {
        const ConstraintEnd first = resolve(constraint.first_frame);
        const ConstraintEnd second = resolve(constraint.second_frame);
        if (first.body_index == second.body_index)
            throw std::invalid_argument(std::format(
                "multibody constraints: both frames of '{}' belong to one body", constraint.name));
        const auto held = NameHeldDirections(constraint);
        if (held.empty())
            throw std::invalid_argument(
                std::format("multibody constraints: '{}' holds nothing", constraint.name));
        constraints_.push_back(
            {constraint, first, second, equation_count(),
             static_cast<int>(std::ranges::count(constraint.origins_held_along, true)),
             static_cast<int>(held.size())});
        for (const std::string& direction : held)
            equation_names_.push_back(constraint.name + " " + direction);
    }
}

void MultibodyConstraints::CalcEquations(const MultibodyEvaluationContext& context,
                                         ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace, false);
}

void MultibodyConstraints::CalcEquations(const MultibodyEvaluationContext& context,
                                         ConstraintWorkspace& workspace, bool by_angle) const {
    model_->CalcRigidBodyFrameSpatialAccelerationsRelativeToWorldExpressedInWorld(
        context, workspace.zero_velocity_derivatives_, &workspace.body_angular_accelerations_,
        &workspace.body_origin_accelerations_);
    const auto calc_motion = [&](const ConstraintEnd& end) -> BodyMotion {
        if (!end.body) return {};
        const auto velocity =
            model_->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(context, *end.body);
        return {model_->CalcPoseInWorld(context, *end.body).translation(),
                velocity.angular_velocity_radians_per_second(),
                velocity.translational_velocity_at_frame_origin_meters_per_second(),
                workspace.body_angular_accelerations_.col(end.body_index),
                workspace.body_origin_accelerations_.col(end.body_index)};
    };
    for (const ResolvedConstraint& constraint : constraints_) {
        const auto first = model_->CalcPoseInWorld(context, constraint.stated.first_frame);
        const auto second = model_->CalcPoseInWorld(context, constraint.stated.second_frame);
        CalcRelativeJacobians(context, constraint, second.translation(), workspace);
        const double translation_rounding =
            1e-13 + 8.0 * std::numeric_limits<double>::epsilon() *
                        second.translation().lpNorm<Eigen::Infinity>();
        const double point_motion = workspace.relative_point_jacobian_.norm();
        const double angular_motion = workspace.relative_angular_jacobian_.norm();
        const FramePairEquations described =
            DescribeFramePair(constraint.stated, first, second, calc_motion(constraint.first),
                              calc_motion(constraint.second), by_angle);
        for (int i = 0; i < described.count; ++i) {
            const BodyPairEquation& equation = described.equations[static_cast<std::size_t>(i)];
            const int row = constraint.first_row + i;
            workspace.position_errors_[row] = equation.position_error;
            workspace.acceleration_biases_[row] = equation.acceleration_bias;
            workspace.velocity_jacobian_.row(row).noalias() =
                equation.force_direction.transpose() * workspace.relative_point_jacobian_;
            workspace.velocity_jacobian_.row(row).noalias() +=
                equation.torque_direction.transpose() * workspace.relative_angular_jacobian_;
            const bool holds_translation = i < constraint.translation_count;
            workspace.rounding_errors_[row] = holds_translation ? translation_rounding : 1e-13;
            workspace.largest_row_sizes_[row] = holds_translation ? point_motion : angular_motion;
        }
    }
}

void MultibodyConstraints::CalcRelativeJacobians(const MultibodyEvaluationContext& context,
                                                 const ResolvedConstraint& constraint,
                                                 const Vector3d& point_in_world,
                                                 ConstraintWorkspace& workspace) const {
    workspace.relative_angular_jacobian_.setZero();
    workspace.relative_point_jacobian_.setZero();
    for (const auto& [end, sign] :
         {std::pair{&constraint.first, -1.0}, std::pair{&constraint.second, 1.0}}) {
        if (!end->body) continue;
        const auto body = model_->CalcPoseInWorld(context, *end->body);
        model_->CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            context, *end->body,
            body.rotation().transpose() * (point_in_world - body.translation()),
            &workspace.angular_jacobian_, &workspace.point_jacobian_);
        workspace.relative_angular_jacobian_ += sign * workspace.angular_jacobian_;
        workspace.relative_point_jacobian_ += sign * workspace.point_jacobian_;
    }
}

// With M = L L^T and L^-1 J^T = Q R, the response of the equations to the multipliers is
// J M^-1 J^T = R^T R. It is never formed: of a light part between heavy ones it would keep half the
// digits.
void MultibodyConstraints::FactorResponse(const MultibodyEvaluationContext& context,
                                          ConstraintWorkspace& workspace) const {
    // Everything here is weighed with this inertia. It has to be the one that the motion without
    // constraints is calculated with.
    model_->CalcGeneralizedMassMatrix(context, workspace.mass_matrix_);
    workspace.mass_factor_.compute(workspace.mass_matrix_);
    if (workspace.mass_factor_.info() != Eigen::Success)
        throw std::runtime_error(
            "multibody constraints: masses differ so much that the mass matrix has lost digits it "
            "cannot do without");
    workspace.weighted_jacobian_ = workspace.velocity_jacobian_.transpose();
    workspace.mass_factor_.matrixL().solveInPlace(workspace.weighted_jacobian_);
    workspace.weighted_sizes_ = workspace.weighted_jacobian_.colwise().norm();
    workspace.orthogonal_.compute(workspace.weighted_jacobian_);
    // An equation says nothing where its frames only move across the direction it holds, or where
    // it adds nothing to those before it.
    constexpr double kNegligible = 1e-12;
    for (Eigen::Index row = 0; row < equation_count(); ++row)
        if (row >= workspace.weighted_jacobian_.rows() ||
            !(workspace.velocity_jacobian_.row(row).norm() >
              kNegligible * workspace.largest_row_sizes_[row]) ||
            !(std::abs(workspace.orthogonal_.matrixQR()(row, row)) >
              kNegligible * workspace.weighted_sizes_[row]))
            throw ConstraintFailure(
                std::format("multibody constraints: at this position '{}' says no more than other "
                            "equations and the joints do",
                            equation_names_[static_cast<std::size_t>(row)]));
}

void MultibodyConstraints::SolveResponse(ConstraintWorkspace& workspace) const {
    const Eigen::Index count = equation_count();
    const auto upper =
        workspace.orthogonal_.matrixQR().topRows(count).triangularView<Eigen::Upper>();
    workspace.multipliers_ = workspace.equation_rates_;
    upper.transpose().solveInPlace(workspace.multipliers_);
    workspace.velocity_change_.setZero();
    workspace.velocity_change_.head(count) = workspace.multipliers_;
    workspace.orthogonal_.householderQ().applyThisOnTheLeft(workspace.velocity_change_,
                                                            workspace.reflection_products_);
    workspace.mass_factor_.matrixU().solveInPlace(workspace.velocity_change_);
    upper.solveInPlace(workspace.multipliers_);
}

void MultibodyConstraints::ApplyConstraintForces(
    const MultibodyEvaluationContext& context, ConstraintWorkspace& workspace,
    Eigen::Ref<VectorXd> generalized_velocity_derivatives) const {
    CalcEquations(context, workspace);
    FactorResponse(context, workspace);
    workspace.equation_rates_ = -workspace.acceleration_biases_;
    workspace.equation_rates_.noalias() -=
        workspace.velocity_jacobian_ * generalized_velocity_derivatives;
    SolveResponse(workspace);
    generalized_velocity_derivatives += workspace.velocity_change_;
}

void MultibodyConstraints::ClosePositions(MultibodyEvaluationContext& context,
                                          ConstraintWorkspace& workspace) const {
    if (!TryClosePositions(context, workspace, false))
        throw ConstraintFailure(
            "multibody constraints: no closed position was found nearby; still open are " +
            ListErrors(workspace.position_errors_,
                       0.5 * workspace.position_errors_.lpNorm<Eigen::Infinity>()));
}

bool MultibodyConstraints::TryClosePositions(MultibodyEvaluationContext& context,
                                             ConstraintWorkspace& workspace, bool by_angle) const {
    constexpr int kMostSteps = 20;
    constexpr double kLongestStep = 0.5;
    double largest_before = std::numeric_limits<double>::infinity();
    for (int step = 0;; ++step) {
        CalcEquations(context, workspace, by_angle);
        // As far as rounding lets them close. What is left open differently from one step of an
        // integrator to the next makes its solution jitter, the more the closer to a dead point.
        const double largest = workspace.position_errors_.lpNorm<Eigen::Infinity>();
        const bool is_closed =
            (workspace.position_errors_.array().abs() <= workspace.rounding_errors_.array()).all();
        if (is_closed && (largest <= 1e-15 || largest > 0.1 * largest_before)) return true;
        largest_before = largest;
        FactorResponse(context, workspace);
        workspace.equation_rates_ = -workspace.position_errors_;
        SolveResponse(workspace);
        if (step == kMostSteps ||
            !(workspace.velocity_change_.lpNorm<Eigen::Infinity>() <= kLongestStep))
            return false;

        MovePositions(context, workspace);
    }
}

void MultibodyConstraints::MovePositions(MultibodyEvaluationContext& context,
                                         ConstraintWorkspace& workspace) const {
    VectorXd& positions = workspace.positions_;
    model_->MapGeneralizedVelocitiesToPositionDerivatives(context, workspace.velocity_change_,
                                                          &positions);
    positions += context.generalized_positions();
    // An integrator lets the length of a quaternion drift, which means nothing here. Brought back
    // to one now and then it would leave a jump in the history of a multistep method.
    for (const auto& block : model_->coordinate_blocks()) {
        if (block.kind != multibody_model::MechanicalCoordinateKind::kFreeQuaternion) continue;
        const int start = block.positions.start();
        positions.segment<4>(start) *= context.generalized_positions().segment<4>(start).norm() /
                                       positions.segment<4>(start).norm();
    }
    model_->SetGeneralizedPositions(&context, positions);
}

void MultibodyConstraints::CloseVelocities(MultibodyEvaluationContext& context,
                                           ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace);
    FactorResponse(context, workspace);
    VectorXd velocities = context.generalized_velocities();
    // Of large velocities rounding leaves more than there need be, which a second pass takes out.
    for (int pass = 0; pass < 2; ++pass) {
        workspace.equation_rates_.noalias() = -(workspace.velocity_jacobian_ * velocities);
        SolveResponse(workspace);
        velocities += workspace.velocity_change_;
    }
    model_->SetGeneralizedVelocities(&context, velocities);
}

std::vector<ConstraintReaction> MultibodyConstraints::CalcReactions(
    const MultibodyEvaluationContext& context, const VectorXd& multipliers) const {
    std::vector<ConstraintReaction> reactions;
    for (const ResolvedConstraint& constraint : constraints_) {
        ConstraintReaction& reaction = reactions.emplace_back(constraint.stated.name,
                                                              Vector3d::Zero(), Vector3d::Zero());
        const FramePairEquations described = DescribeFramePair(
            constraint.stated, model_->CalcPoseInWorld(context, constraint.stated.first_frame),
            model_->CalcPoseInWorld(context, constraint.stated.second_frame), {}, {});
        for (int i = 0; i < described.count; ++i) {
            const BodyPairEquation& equation = described.equations[static_cast<std::size_t>(i)];
            const double multiplier = multipliers[constraint.first_row + i];
            reaction.force_in_world_newtons += multiplier * equation.force_direction;
            reaction.torque_in_world_newton_metres += multiplier * equation.torque_direction;
        }
    }
    return reactions;
}

void MultibodyConstraints::AppendBodyWrenches(
    const MultibodyEvaluationContext& context, const VectorXd& multipliers,
    std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) const {
    const auto reactions = CalcReactions(context, multipliers);
    for (std::size_t i = 0; i < constraints_.size(); ++i) {
        const Vector3d point =
            model_->CalcPoseInWorld(context, constraints_[i].stated.second_frame).translation();
        for (const auto& [end, sign] :
             {std::pair{&constraints_[i].first, -1.0}, std::pair{&constraints_[i].second, 1.0}}) {
            if (!end->body) continue;
            const auto body = model_->CalcPoseInWorld(context, *end->body);
            body_wrenches.push_back({*end->body,
                                     body.rotation().transpose() * (point - body.translation()),
                                     model_->world_frame(),
                                     sign * reactions[i].torque_in_world_newton_metres,
                                     sign * reactions[i].force_in_world_newtons});
        }
    }
}

}  // namespace orvd::multibody_constraints
