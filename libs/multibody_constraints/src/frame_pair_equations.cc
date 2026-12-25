#include "orvd/multibody_constraints/multibody_constraints.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <format>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <utility>

namespace orvd::multibody_constraints {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::FrameHandle;
using multibody_model::MultibodyEvaluationContext;

// One equation between bodies A and B. Its rate is
//     force_direction . (v_B - v_A) + torque_direction . (w_B - w_A)
// with both velocities taken at the origin of the second frame. A unit multiplier is therefore that
// force and torque on B there, and their opposites on A at the same point of space.
struct BodyPairEquation {
    double position_error{};
    Eigen::Vector3d force_direction{Eigen::Vector3d::Zero()};
    Eigen::Vector3d torque_direction{Eigen::Vector3d::Zero()};
    double acceleration_bias{};
};

struct FramePairEquations {
    std::array<BodyPairEquation, 6> equations;
    int count{};
};

// Of a body, in the world, the accelerations at zero generalized velocity derivatives.
struct BodyMotion {
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_velocity{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_acceleration{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin_acceleration{Eigen::Vector3d::Zero()};
};

Vector3d VelocityAt(const BodyMotion& body, const Vector3d& point) {
    return body.origin_velocity + body.angular_velocity.cross(point - body.origin);
}

Vector3d AccelerationAt(const BodyMotion& body, const Vector3d& point) {
    const Vector3d arm = point - body.origin;
    return body.origin_acceleration + body.angular_acceleration.cross(arm) +
           body.angular_velocity.cross(body.angular_velocity.cross(arm));
}

// The translations first, then the rotations, in the order of NameHeldDirections.
//
// A rotation that is held altogether is measured by the sines of its angle, which also vanish at
// half a turn. Where positions are closed from afar it is measured `by_angle` instead: the error
// is the angle itself about each axis of the first frame, and its rate the relative spin about
// that axis, which is right for small angles and leads to the same way round from any other.
// The biases are then of no use.
FramePairEquations DescribeFramePair(const FramePairConstraint& constraint,
                                     const multibody_model::RigidPose& first_pose,
                                     const multibody_model::RigidPose& second_pose,
                                     const BodyMotion& first_body, const BodyMotion& second_body,
                                     bool by_angle = false) {
    FramePairEquations result;
    const auto append = [&result](const BodyPairEquation& equation) {
        result.equations[static_cast<std::size_t>(result.count++)] = equation;
    };

    const Vector3d point = second_pose.translation();
    const Vector3d offset = point - first_pose.translation();
    const Vector3d relative_velocity =
        VelocityAt(second_body, point) - VelocityAt(first_body, point);
    // As the first body sees it, which turns.
    const Vector3d relative_acceleration =
        AccelerationAt(second_body, point) - AccelerationAt(first_body, point) -
        2.0 * first_body.angular_velocity.cross(relative_velocity);
    for (int axis = 0; axis < 3; ++axis) {
        if (!constraint.origins_held_along[static_cast<std::size_t>(axis)]) continue;
        const Vector3d direction = first_pose.rotation().col(axis);
        append({direction.dot(offset), direction, Vector3d::Zero(),
                direction.dot(relative_acceleration)});
    }

    // A rotation is held by products of an axis of each frame. For small turns each sum below is
    // the angle about one axis of the first frame.
    struct AxisProduct {
        double weight;
        int first_axis, second_axis;
    };
    const Vector3d relative_spin = second_body.angular_velocity - first_body.angular_velocity;
    const Vector3d relative_spin_rate =
        second_body.angular_acceleration - first_body.angular_acceleration;
    const auto hold = [&](std::initializer_list<AxisProduct> products) {
        BodyPairEquation equation;
        for (const auto& [weight, first_axis, second_axis] : products) {
            const Vector3d on_first = first_pose.rotation().col(first_axis);
            const Vector3d on_second = second_pose.rotation().col(second_axis);
            const Vector3d normal = on_second.cross(on_first);
            equation.position_error += weight * on_first.dot(on_second);
            equation.torque_direction += weight * normal;
            equation.acceleration_bias +=
                weight *
                (relative_spin_rate.dot(normal) +
                 relative_spin.dot(second_body.angular_velocity.cross(on_second).cross(on_first) +
                                   on_second.cross(first_body.angular_velocity.cross(on_first))));
        }
        append(equation);
    };
    constexpr int x = 0, y = 1, z = 2;
    switch (constraint.held_rotation) {
        case HeldRotation::kNothing:
            break;
        case HeldRotation::kFirstXPerpendicularToSecondY:
            hold({{-1.0, x, y}});
            break;
        case HeldRotation::kZAxesParallel:
            hold({{-1.0, y, z}});
            hold({{1.0, x, z}});
            break;
        case HeldRotation::kEverything:
            hold({{0.5, z, y}, {-0.5, y, z}});
            hold({{0.5, x, z}, {-0.5, z, x}});
            hold({{0.5, y, x}, {-0.5, x, y}});
            if (by_angle) {
                const Eigen::AngleAxisd turn(
                    Eigen::Matrix3d(first_pose.rotation().transpose() * second_pose.rotation()));
                for (int axis = 0; axis < 3; ++axis) {
                    auto& equation =
                        result.equations[static_cast<std::size_t>(result.count - 3 + axis)];
                    equation.position_error = turn.angle() * turn.axis()[axis];
                    equation.torque_direction = first_pose.rotation().col(axis);
                }
            }
            break;
    }
    return result;
}

std::vector<std::string> NameHeldDirections(const FramePairConstraint& constraint) {
    std::vector<std::string> names;
    for (std::size_t axis = 0; axis < 3; ++axis)
        if (constraint.origins_held_along[axis])
            names.push_back(std::string("along ") + "xyz"[axis]);
    switch (constraint.held_rotation) {
        case HeldRotation::kNothing:
            break;
        case HeldRotation::kFirstXPerpendicularToSecondY:
            names.emplace_back("between the first x and the second y axis");
            break;
        case HeldRotation::kZAxesParallel:
            names.insert(names.end(), {"about x", "about y"});
            break;
        case HeldRotation::kEverything:
            names.insert(names.end(), {"about x", "about y", "about z"});
            break;
    }
    return names;
}

}  // namespace

MultibodyConstraints::ResolvedFramePair MultibodyConstraints::Resolve(
    FramePairConstraint stated, const MultibodyEvaluationContext& context) {
    const auto resolve_end = [&](FrameHandle frame) {
        ConstraintEnd end{std::nullopt, -1};
        if (const auto origin = model_->CalcFrameOriginAsBodyFixedPoint(context, frame)) {
            end.body = origin->body;
            for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index)
                if (model_->GetRigidBody(body_index) == origin->body) end.body_index = body_index;
        }
        return end;
    };
    const ConstraintEnd first = resolve_end(stated.first_frame);
    const ConstraintEnd second = resolve_end(stated.second_frame);
    if (first.body_index == second.body_index)
        throw std::invalid_argument(std::format(
            "multibody constraints: both frames of '{}' belong to one body", stated.name));
    const auto held = NameHeldDirections(stated);
    if (held.empty())
        throw std::invalid_argument(
            std::format("multibody constraints: '{}' holds nothing", stated.name));
    for (const std::string& direction : held)
        equation_names_.push_back(stated.name + " " + direction);
    const int translations = static_cast<int>(std::ranges::count(stated.origins_held_along, true));
    return {std::move(stated), first, second, translations};
}

void MultibodyConstraints::CalcRows(const ResolvedFramePair& pair, EquationRows rows,
                                    const MultibodyEvaluationContext& context,
                                    ConstraintWorkspace& workspace, bool assembling) const {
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
    const auto first = model_->CalcPoseInWorld(context, pair.stated.first_frame);
    const auto second = model_->CalcPoseInWorld(context, pair.stated.second_frame);
    CalcRelativeJacobians(context, pair.first, pair.second, second.translation(), workspace);
    const double translation_rounding =
        1e-13 + 8.0 * std::numeric_limits<double>::epsilon() *
                    second.translation().lpNorm<Eigen::Infinity>();
    const double point_motion = workspace.relative_point_jacobian_.norm();
    const double angular_motion = workspace.relative_angular_jacobian_.norm();
    const FramePairEquations described =
        DescribeFramePair(pair.stated, first, second, calc_motion(pair.first),
                          calc_motion(pair.second), assembling);
    for (int i = 0; i < described.count; ++i) {
        const BodyPairEquation& equation = described.equations[static_cast<std::size_t>(i)];
        const int row = rows.first + i;
        workspace.position_errors_[row] = equation.position_error;
        workspace.acceleration_biases_[row] = equation.acceleration_bias;
        workspace.velocity_jacobian_.row(row).noalias() =
            equation.force_direction.transpose() * workspace.relative_point_jacobian_;
        workspace.velocity_jacobian_.row(row).noalias() +=
            equation.torque_direction.transpose() * workspace.relative_angular_jacobian_;
        const bool holds_translation = i < pair.translation_count;
        workspace.rounding_errors_[row] = holds_translation ? translation_rounding : 1e-13;
        workspace.largest_row_sizes_[row] = holds_translation ? point_motion : angular_motion;
    }
}

void MultibodyConstraints::AppendHeldPoints(const ResolvedFramePair& pair, int body_index,
                                            const MultibodyEvaluationContext& context,
                                            std::vector<Vector3d>& points) const {
    // On both bodies the velocity is taken at the second origin, even for a rotation alone.
    if (pair.first.body_index == body_index || pair.second.body_index == body_index)
        points.push_back(model_->CalcPoseInWorld(context, pair.stated.second_frame).translation());
}

void MultibodyConstraints::SetEquationScales(const ResolvedFramePair& pair, EquationRows rows,
                                             const MultibodyEvaluationContext& context,
                                             ConstraintWorkspace& workspace) const {
    auto& start = workspace.start_;
    const auto calc_scale = [&](MatrixXd motion) {
        start.squared_speeds.matrixU().solveInPlace<Eigen::OnTheRight>(motion);
        const double fastest = motion.jacobiSvd().singularValues()[0];
        return fastest > 1e-8 ? 1.0 / fastest : 1.0;  // The joints keep the frames together.
    };
    const auto second = model_->CalcPoseInWorld(context, pair.stated.second_frame);
    CalcRelativeJacobians(context, pair.first, pair.second, second.translation(), workspace);
    auto scales = start.equation_scales.segment(rows.first, rows.count);
    scales.head(pair.translation_count).setConstant(calc_scale(workspace.relative_point_jacobian_));
    scales.tail(rows.count - pair.translation_count)
        .setConstant(calc_scale(workspace.relative_angular_jacobian_));
}

ConstraintReaction MultibodyConstraints::CalcReaction(
    const ResolvedFramePair& pair, const MultibodyEvaluationContext& context,
    const Eigen::Ref<const VectorXd>& multipliers) const {
    ConstraintReaction reaction{pair.stated.name, Vector3d::Zero(), Vector3d::Zero()};
    const FramePairEquations described = DescribeFramePair(
        pair.stated, model_->CalcPoseInWorld(context, pair.stated.first_frame),
        model_->CalcPoseInWorld(context, pair.stated.second_frame), {}, {});
    for (int i = 0; i < described.count; ++i) {
        const BodyPairEquation& equation = described.equations[static_cast<std::size_t>(i)];
        const double multiplier = multipliers[i];
        reaction.force_in_world_newtons += multiplier * equation.force_direction;
        reaction.torque_in_world_newton_metres += multiplier * equation.torque_direction;
    }
    return reaction;
}

void MultibodyConstraints::AppendBodyWrenches(
    const ResolvedFramePair& pair, const MultibodyEvaluationContext& context,
    const ConstraintReaction& reaction,
    std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) const {
    const Vector3d point = model_->CalcPoseInWorld(context, pair.stated.second_frame).translation();
    for (const auto& [end, sign] :
         {std::pair{&pair.first, -1.0}, std::pair{&pair.second, 1.0}}) {
        if (!end->body) continue;
        const auto body = model_->CalcPoseInWorld(context, *end->body);
        body_wrenches.push_back({*end->body,
                                 body.rotation().transpose() * (point - body.translation()),
                                 model_->world_frame(),
                                 sign * reaction.torque_in_world_newton_metres,
                                 sign * reaction.force_in_world_newtons});
    }
}

double MultibodyConstraints::EstimateJacobianRemainder(
    MultibodyEvaluationContext& context, const Eigen::Ref<const VectorXd>& from) const {
    // One estimate covers all frame pairs. For short steps the joint axes are taken as they
    // stand at the end of the step.
    const VectorXd velocities = context.generalized_velocities();
    VectorXd way(velocities.size());
    model_->MapGeneralizedPositionDerivativesToVelocities(
        context, context.generalized_positions() - from, &way);
    // Bodies that take the way in a second turn at this rate.
    model_->SetGeneralizedVelocities(&context, way);
    double turn = 0.0;
    for (int body_index = 0; body_index < model_->num_rigid_bodies(); ++body_index) {
        const auto motion = model_->CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
            context, model_->GetRigidBody(body_index));
        turn = std::max(turn, motion.angular_velocity_radians_per_second().norm());
    }
    model_->SetGeneralizedVelocities(&context, velocities);

    // A scaled frame-pair row of size one contains products of up to three rotating directions.
    // Quadratic interpolation then leaves at most (3/2 turn)^3 / (9 sqrt(3)). This is an estimate:
    // long slides and rows that have grown since the start can increase the remainder.
    return 0.22 * turn * turn * turn;
}

}  // namespace orvd::multibody_constraints
