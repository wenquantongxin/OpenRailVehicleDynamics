#include "orvd/multibody_constraints/multibody_constraints.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <stdexcept>
#include <utility>

#include "body_motion.h"

namespace orvd::multibody_constraints {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using multibody_model::MultibodyEvaluationContext;

struct LineOfAction {
    Vector3d first, second, direction;
    double length;
};

LineOfAction CalcLine(const multibody_model::MultibodyModel& model,
                      const MultibodyEvaluationContext& context, const DistanceConstraint& link,
                      bool assembling) {
    const Vector3d first = model.CalcPoseInWorld(context, link.first_frame).translation();
    const Vector3d second = model.CalcPoseInWorld(context, link.second_frame).translation();
    const Vector3d offset = second - first;
    const double length = offset.stableNorm();
    if (length == 0.0) {
        const auto reason = std::format(
            "multibody constraints: the frame origins of '{}' coincide, leaving no direction "
            "in which to hold their distance of {:.6g} m", link.name, link.distance_meters);
        if (assembling) throw StartOffConstraints(reason);
        throw ConstraintFailure(reason);
    }
    return {first, second, offset / length, length};
}

// Suppose the relative displacement follows its chord c + s h, -1 <= s <= 1, and the relative
// point Jacobian is unchanged since assembly. Its scaled operator norm is then at most one.
// For the unit direction u, writing t for the distance along the chord in units of its clearance
// from the origin gives u = (1,t) / sqrt(1+t^2) in suitable axes. Differentiation gives
// |d^3 u/dt^3|² = 9 (1+4t^4)/(1+t²)^6 <= 9/(1+t²)^3, so |d^3 u/ds^3| <= 3 (|h| / |c+s h|)^3.
// The maximum of |(s+1)s(s-1)| / 3! is 1/(9 sqrt(3)). A radial chord needs no change of direction
// unless it passes through zero, where there is no direction at all.
// This bounds one row's quadratic interpolation error under these assumptions alone.
double ChordRemainder(const Vector3d& start, const Vector3d& end) {
    const Vector3d centre = 0.5 * (start + end);
    const Vector3d half = 0.5 * (end - start);
    const double length = half.stableNorm();
    if (length == 0.0) return 0.0;
    const double nearest = std::clamp(-centre.dot(half / length) / length, -1.0, 1.0);
    const double clearance = (centre + nearest * half).stableNorm();
    if (clearance == 0.0) return std::numeric_limits<double>::infinity();
    const double ratio = length / clearance;
    return ratio * ratio * ratio / (3.0 * std::sqrt(3.0));
}

}  // namespace

MultibodyConstraints::ResolvedDistance MultibodyConstraints::Resolve(
    DistanceConstraint stated, const MultibodyEvaluationContext& context) {
    const auto [first, second] =
        ResolveEnds(stated.first_frame, stated.second_frame, stated.name, context);
    if (!(std::isfinite(stated.distance_meters) && stated.distance_meters > 0.0))
        throw std::invalid_argument(std::format(
            "multibody constraints: '{}' must hold a finite positive distance", stated.name));
    equation_names_.push_back(stated.name + " distance");
    distance_indices_.push_back(constraints_.size());
    return {std::move(stated), first, second};
}

void MultibodyConstraints::CalcRows(const ResolvedDistance& link, EquationRows rows,
                                    const MultibodyEvaluationContext& context,
                                    ConstraintWorkspace& workspace, Purpose purpose) const {
    const auto line =
        CalcLine(*model_, context, link.stated, purpose == Purpose::kAssembling);
    CalcRelativeJacobian(context, link.first, link.second, line.first, line.second, workspace);
    const auto motion = [&](const ConstraintEnd& end) {
        return purpose == Purpose::kAccelerating ? CalcBodyMotion(end, context, workspace)
                                                 : internal::BodyMotion{};
    };
    const auto first = motion(link.first), second = motion(link.second);
    const Vector3d velocity = VelocityAt(second, line.second) - VelocityAt(first, line.first);
    const Vector3d transverse = velocity - line.direction.dot(velocity) * line.direction;
    const Vector3d bias = AccelerationAt(second, line.second) - AccelerationAt(first, line.first);

    // For g = |p2 - p1| - L the rate of the unit direction is transverse / length.
    const int row = rows.first;
    workspace.position_errors_[row] = line.length - link.stated.distance_meters;
    UnitLoads load(1, 6);
    load << Vector3d::Zero().transpose(), line.direction.transpose();
    SetJacobianRows(link.first, link.second, rows, load, workspace);
    workspace.acceleration_biases_[row] =
        line.direction.dot(bias) + transverse.squaredNorm() / line.length;
    workspace.largest_row_sizes_[row] = workspace.relative_jacobian_.bottomRows<3>().norm();
    workspace.rounding_errors_[row] =
        1e-13 + 8.0 * std::numeric_limits<double>::epsilon() *
                    std::max(line.first.lpNorm<Eigen::Infinity>(),
                             line.second.lpNorm<Eigen::Infinity>());
}

void MultibodyConstraints::AppendHeldPoints(const ResolvedDistance& link, int body_index,
                                            const MultibodyEvaluationContext& context,
                                            std::vector<Vector3d>& points) const {
    if (link.first.body_index == body_index)
        points.push_back(model_->CalcPoseInWorld(context, link.stated.first_frame).translation());
    if (link.second.body_index == body_index)
        points.push_back(model_->CalcPoseInWorld(context, link.stated.second_frame).translation());
}

void MultibodyConstraints::SetEquationScales(const ResolvedDistance& link, EquationRows rows,
                                             const MultibodyEvaluationContext& context,
                                             ConstraintWorkspace& workspace,
                                             IndependenceAtStart& start) const {
    const auto line = CalcLine(*model_, context, link.stated, false);
    CalcRelativeJacobian(context, link.first, link.second, line.first, line.second, workspace);
    start.equation_scales[rows.first] =
        start.EquationScale(workspace.relative_jacobian_.bottomRows<3>());
}

ConstraintReaction MultibodyConstraints::CalcReaction(
    const ResolvedDistance& link, const MultibodyEvaluationContext& context,
    const Eigen::Ref<const VectorXd>& multipliers) const {
    const auto line = CalcLine(*model_, context, link.stated, false);
    return {link.stated.name, multipliers[0] * line.direction, Vector3d::Zero()};
}

void MultibodyConstraints::AppendBodyWrenches(
    const ResolvedDistance& link, const MultibodyEvaluationContext& context,
    const ConstraintReaction& reaction,
    std::vector<multibody_model::AppliedBodyWrench>& body_wrenches) const {
    for (const auto& [frame, sign] : {std::pair{link.stated.first_frame, -1.0},
                                     std::pair{link.stated.second_frame, 1.0}}) {
        if (const auto origin = model_->CalcFrameOriginAsBodyFixedPoint(context, frame))
            body_wrenches.push_back({origin->body, origin->position_in_body_frame_meters,
                                     model_->world_frame(), Vector3d::Zero(),
                                     sign * reaction.force_in_world_newtons});
    }
}

Vector3d MultibodyConstraints::LineOfActionAt(const MultibodyEvaluationContext& context,
                                              std::size_t index) const {
    const auto& link = std::get<ResolvedDistance>(constraints_[index].equations).stated;
    return model_->CalcPoseInWorld(context, link.second_frame).translation() -
           model_->CalcPoseInWorld(context, link.first_frame).translation();
}

void MultibodyConstraints::RecordStepEndLines(const MultibodyEvaluationContext& context,
                                              ConstraintWorkspace& workspace) const {
    auto& lines = workspace.lines_at_step_end_;
    lines.resize(distance_indices_.size());
    for (std::size_t i = 0; i < lines.size(); ++i)
        lines[i] = LineOfActionAt(context, distance_indices_[i]);
}

double MultibodyConstraints::EstimateDirectionRemainder(
    const Eigen::Ref<const VectorXd>& from, const VectorXd& to,
    const MatrixXd& start, const MatrixXd& middle, const MatrixXd& end,
    MultibodyEvaluationContext& context, ConstraintWorkspace& workspace) const {
    if (distance_indices_.empty()) return 0.0;
    // Form each chord from the two ends of this step, whatever position was sampled last.
    model_->SetGeneralizedPositions(&context, from);
    double squares = 0.0;
    for (std::size_t i = 0; i < distance_indices_.size(); ++i) {
        const auto offset = LineOfActionAt(context, distance_indices_[i]);
        const double error = ChordRemainder(offset, workspace.lines_at_step_end_[i]);
        squares += error * error;
    }

    // On a curved path the chord and the turning of bodies give estimates only. Also measure the
    // actual departures at the two extrema of the cubic error factor. They capture a cubic exactly,
    // but cannot bound all higher orders. Both samples serve all distances in this step.
    const double at = 1.0 / std::sqrt(3.0);
    for (const double s : {-at, at}) {
        const MatrixXd sample =
            MeasureJacobianAt(0.5 * ((1.0 - s) * from + (1.0 + s) * to), context, workspace);
        double deviation = 0.0;
        for (const auto index : distance_indices_) {
            const int row = constraints_[index].rows.first;
            const auto interpolated = middle.row(row) +
                (0.5 * (s * s - s)) * (start.row(row) - middle.row(row)) +
                (0.5 * (s * s + s)) * (end.row(row) - middle.row(row));
            deviation += (sample.row(row) - interpolated).squaredNorm();
        }
        squares = std::max(squares, deviation);
    }
    return std::sqrt(squares);
}

}  // namespace orvd::multibody_constraints
