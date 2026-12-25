#include "orvd/multibody_constraints/multibody_constraints.h"

#include <format>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "body_motion.h"
#include "orvd/multibody_constraints/constraint_failure.h"

namespace orvd::multibody_constraints {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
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
                                           std::vector<Constraint> constraints)
    : model_(&model) {
    if (model.num_generalized_velocities() == 0)
        throw std::invalid_argument(
            "multibody constraints: the joints leave no motion for constraints to hold");
    const auto context = model.CreateDefaultContext();
    constraints_.reserve(constraints.size());
    for (Constraint& declaration : constraints) {
        const int first = equation_count();
        std::visit(
            [&](auto& stated) {
                const bool permitted = stated.may_be_redundant;
                auto equations = Resolve(std::move(stated), *context);
                constraints_.push_back(
                    {std::move(equations), {first, equation_count() - first}, permitted});
                has_permission_ |= permitted;
            },
            declaration);
    }
}

void MultibodyConstraints::CalcEquations(const MultibodyEvaluationContext& context,
                                         ConstraintWorkspace& workspace) const {
    CalcEquations(context, workspace, false);
}

void MultibodyConstraints::CalcEquations(const MultibodyEvaluationContext& context,
                                         ConstraintWorkspace& workspace, bool assembling) const {
    if (coupling_count_ != constraints_.size())
        model_->CalcRigidBodyFrameSpatialAccelerationsRelativeToWorldExpressedInWorld(
            context, workspace.zero_velocity_derivatives_, &workspace.body_angular_accelerations_,
            &workspace.body_origin_accelerations_);
    ForEachConstraint([&](const auto& equations, EquationRows rows) {
        CalcRows(equations, rows, context, workspace, assembling);
    });
}

std::pair<MultibodyConstraints::ConstraintEnd, MultibodyConstraints::ConstraintEnd>
MultibodyConstraints::ResolveEnds(multibody_model::FrameHandle first_frame,
                                 multibody_model::FrameHandle second_frame,
                                 const std::string& name,
                                 const MultibodyEvaluationContext& context) const {
    const auto resolve_end = [&](multibody_model::FrameHandle frame) {
        ConstraintEnd end{std::nullopt, -1};
        if (const auto origin = model_->CalcFrameOriginAsBodyFixedPoint(context, frame)) {
            end.body = origin->body;
            for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index)
                if (model_->GetRigidBody(body_index) == origin->body) end.body_index = body_index;
        }
        return end;
    };
    const ConstraintEnd first = resolve_end(first_frame);
    const ConstraintEnd second = resolve_end(second_frame);
    if (first.body_index == second.body_index)
        throw std::invalid_argument(std::format(
            "multibody constraints: both frames of '{}' belong to one body", name));
    return {first, second};
}

internal::BodyMotion MultibodyConstraints::CalcBodyMotion(
    const ConstraintEnd& end, const MultibodyEvaluationContext& context,
    const ConstraintWorkspace& workspace) const {
    if (!end.body) return {};
    const auto velocity =
        model_->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(context, *end.body);
    return {model_->CalcPoseInWorld(context, *end.body).translation(),
            velocity.angular_velocity_radians_per_second(),
            velocity.translational_velocity_at_frame_origin_meters_per_second(),
            workspace.body_angular_accelerations_.col(end.body_index),
            workspace.body_origin_accelerations_.col(end.body_index)};
}

void MultibodyConstraints::CalcRelativeJacobians(
    const MultibodyEvaluationContext& context, const ConstraintEnd& first,
    const ConstraintEnd& second, const Vector3d& first_point_in_world,
    const Vector3d& second_point_in_world, ConstraintWorkspace& workspace) const {
    workspace.relative_angular_jacobian_.setZero();
    workspace.relative_point_jacobian_.setZero();
    const auto add = [&](const ConstraintEnd& end, const Vector3d& point_in_world, double sign) {
        if (!end.body) return;
        const auto body = model_->CalcPoseInWorld(context, *end.body);
        model_->CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            context, *end.body,
            body.rotation().transpose() * (point_in_world - body.translation()),
            &workspace.angular_jacobian_, &workspace.point_jacobian_);
        workspace.relative_angular_jacobian_ += sign * workspace.angular_jacobian_;
        workspace.relative_point_jacobian_ += sign * workspace.point_jacobian_;
    };
    add(first, first_point_in_world, -1.0);
    add(second, second_point_in_world, 1.0);
}

// With M = L L^T and L^-1 J^T = Q R, the response of the equations to the multipliers is
// J M^-1 J^T = R^T R. It is never formed: of a light part between heavy ones it would keep half the
// digits.
const MatrixXd* MultibodyConstraints::FactorResponse(const MultibodyEvaluationContext& context,
                                                     ConstraintWorkspace& workspace,
                                                     bool closed) const {
    // Everything here is weighed with this inertia. It has to be the one that the motion without
    // constraints is calculated with.
    model_->CalcGeneralizedMassMatrix(context, workspace.mass_matrix_);
    workspace.mass_factor_.compute(workspace.mass_matrix_);
    if (workspace.mass_factor_.info() != Eigen::Success)
        throw std::runtime_error(
            "multibody constraints: masses differ so much that the mass matrix has lost digits it "
            "cannot do without");
    const auto* directions = workspace.reduced() ? &EquationDirections(workspace, closed) : nullptr;
    if (directions) {
        // H = K^T S J. Factor L^-1 H^T exactly as for the original rows. The masses have
        // no say in choosing K, even where a body is much lighter than its neighbours.
        const auto& start = *workspace.start_;
        if (start.count == 0) return directions;
        workspace.combinations_ =
            start.equation_scales.asDiagonal() * directions->leftCols(start.count);
        workspace.weighted_jacobian_.noalias() =
            workspace.velocity_jacobian_.transpose() * workspace.combinations_;
    } else {
        workspace.weighted_jacobian_ = workspace.velocity_jacobian_.transpose();
    }
    workspace.mass_factor_.matrixL().solveInPlace(workspace.weighted_jacobian_);
    workspace.weighted_sizes_ = workspace.weighted_jacobian_.colwise().norm();
    workspace.orthogonal_.compute(workspace.weighted_jacobian_);
    // Reject an equation that can hardly change or adds nothing to the rows before it.
    constexpr double kNegligible = 1e-12;
    if (directions) {
        const auto diagonal = workspace.orthogonal_.matrixQR().diagonal().cwiseAbs();
        for (Eigen::Index i = 0; i < diagonal.size(); ++i)
            if (!(diagonal[i] > kNegligible * workspace.weighted_sizes_[i]))
                throw ConstraintFailure(std::format(
                    "multibody constraints: the loads on {} cannot be determined reliably at "
                    "this position. Check the masses and inertias or use a starting position "
                    "farther from a singularity",
                    NameEquations(directions->col(i))));
        return directions;
    }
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
    return nullptr;
}

void MultibodyConstraints::SolveResponse(ConstraintWorkspace& workspace) const {
    const bool reduced = workspace.reduced();
    const Eigen::Index count = reduced ? workspace.start_->count : equation_count();
    if (count == 0) {
        workspace.velocity_change_.setZero();
        workspace.multipliers_.setZero();
        return;
    }
    const auto upper =
        workspace.orthogonal_.matrixQR().topRows(count).triangularView<Eigen::Upper>();
    auto& loads = reduced ? workspace.independent_multipliers_ : workspace.multipliers_;
    if (reduced)
        loads.noalias() = workspace.combinations_.transpose() * workspace.equation_rates_;
    else
        loads = workspace.equation_rates_;
    upper.transpose().solveInPlace(loads);
    workspace.velocity_change_.setZero();
    workspace.velocity_change_.head(count) = loads;
    workspace.orthogonal_.householderQ().applyThisOnTheLeft(workspace.velocity_change_,
                                                            workspace.reflection_products_);
    workspace.mass_factor_.matrixU().solveInPlace(workspace.velocity_change_);
    upper.solveInPlace(loads);
    if (reduced) workspace.multipliers_.noalias() = workspace.combinations_ * loads;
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
                                             ConstraintWorkspace& workspace,
                                             bool assembling) const {
    constexpr int kMostSteps = 20;
    constexpr double kLongestStep = 0.5;
    double largest_before = std::numeric_limits<double>::infinity();
    for (int step = 0;; ++step) {
        CalcEquations(context, workspace, assembling);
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
    const auto* directions = FactorResponse(context, workspace, true);
    VectorXd velocities = context.generalized_velocities();
    // Of large velocities rounding leaves more than there need be, which a second pass takes out.
    for (int pass = 0; pass < 2; ++pass) {
        workspace.equation_rates_.noalias() = -(workspace.velocity_jacobian_ * velocities);
        SolveResponse(workspace);
        velocities += workspace.velocity_change_;
    }
    model_->SetGeneralizedVelocities(&context, velocities);
    if (directions) RequireCompatibleMotion(context, workspace, *directions);
}

std::vector<ConstraintReaction> MultibodyConstraints::CalcReactions(
    const MultibodyEvaluationContext& context, const VectorXd& multipliers) const {
    std::vector<ConstraintReaction> reactions;
    reactions.reserve(constraints_.size() - coupling_count_);
    ForEachConstraint([&]<class T>(const T& equations, EquationRows rows) {
        if constexpr (!std::is_same_v<T, ResolvedCoupling>)
            reactions.push_back(
                CalcReaction(equations, context, multipliers.segment(rows.first, rows.count)));
    });
    return reactions;
}

std::vector<CouplingLoad> MultibodyConstraints::CalcCouplingLoads(
    const VectorXd& multipliers) const {
    std::vector<CouplingLoad> loads;
    ForEachConstraint([&]<class T>(const T& equations, EquationRows rows) {
        if constexpr (std::is_same_v<T, ResolvedCoupling>) {
            const auto& name = equation_names_[static_cast<std::size_t>(rows.first)];
            equations.ForEachLoad(multipliers[rows.first],
                                  [&](auto load) { loads.push_back({name, load}); });
        }
    });
    return loads;
}

void MultibodyConstraints::AppendAppliedLoads(
    const MultibodyEvaluationContext& context, const VectorXd& multipliers,
    std::vector<multibody_model::AppliedBodyWrench>& body_wrenches,
    std::vector<multibody_model::AppliedRevoluteJointTorque>& torques,
    std::vector<multibody_model::AppliedPrismaticJointForce>& forces) const {
    ForEachConstraint([&]<class T>(const T& equations, EquationRows rows) {
        if constexpr (std::is_same_v<T, ResolvedCoupling>) {
            equations.ForEachLoad(multipliers[rows.first], [&]<class Load>(Load load) {
                if constexpr (std::is_same_v<Load, multibody_model::AppliedRevoluteJointTorque>)
                    torques.push_back(load);
                else
                    forces.push_back(load);
            });
        } else {
            const auto reaction =
                CalcReaction(equations, context, multipliers.segment(rows.first, rows.count));
            AppendBodyWrenches(equations, context, reaction, body_wrenches);
        }
    });
}

}  // namespace orvd::multibody_constraints
