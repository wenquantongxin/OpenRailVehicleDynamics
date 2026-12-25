#include "reaction_uniqueness.h"

#include <algorithm>
#include <cstddef>
#include <variant>

#include <Eigen/QR>

#include "orvd/multibody_constraints/multibody_constraints.h"

namespace orvd::vehicle_simulation::internal {
namespace {

using Eigen::MatrixXd;
using Eigen::VectorXd;
using Torque = multibody_model::AppliedRevoluteJointTorque;
using Force = multibody_model::AppliedPrismaticJointForce;

// In an orthonormal basis of the reported load changes, the norm of a row is the
// largest share that component can have in any unit load. A change of multiplier
// basis, or an unrelated mechanism with a long lever arm, cannot change that share.
VectorXd LargestShares(const MatrixXd& own, const MatrixXd& other, double conversion) {
    MatrixXd loads(own.rows() + other.rows(), own.cols());
    loads << own, conversion * other;
    // The columns stay independent: each spatial constraint reports its own
    // wrench, and each coupling reports its own terms with a nonzero coefficient.
    const MatrixXd basis =
        loads.householderQr().householderQ() * MatrixXd::Identity(loads.rows(), loads.cols());
    return basis.topRows(own.rows()).rowwise().norm();
}

}  // namespace

ReactionUniqueness JudgeReactions(const system_assembly::SystemInstance& system,
                                  const system_assembly::CompiledSystemPlan& plan,
                                  system_assembly::SystemRuntimeContext& context) {
    const auto component = system.GetMultibodyComponentView(context, system.multibody_component());
    const auto& constraints = *system.constraints();
    const auto here = constraints.ExamineIndependence(component.context(),
                                                      *component.constraint_workspace());
    const auto& idle = here.idle_multipliers;
    const VectorXd zero = VectorXd::Zero(idle.rows());
    const auto spatial_count = static_cast<std::size_t>(component.model().num_joints()) +
                               constraints.CalcReactions(component.context(), zero).size();
    const auto term_count = constraints.CalcCouplingLoads(zero).size();
    ReactionUniqueness result;
    result.spatial.resize(spatial_count, {true, true, true, true, true, true});
    result.terms.resize(term_count, true);
    if (idle.cols() == 0) return result;

    // Tree reactions include inertia, gravity and the other loads. Compare with the
    // same state and zero multipliers. Scale the perturbation before subtracting so
    // that a large background reaction does not absorb the change in rounding.
    const auto baseline = plan.CalcJointReactions(context, &zero);
    double scale = 1.0;
    for (const auto& reaction : baseline)
        scale = std::max({scale, reaction.force_in_world_newtons.lpNorm<Eigen::Infinity>(),
                          reaction.torque_in_world_newton_metres.lpNorm<Eigen::Infinity>()});

    const auto rows = static_cast<Eigen::Index>(3 * spatial_count + term_count);
    MatrixXd forces = MatrixXd::Zero(rows, idle.cols());
    MatrixXd torques = MatrixXd::Zero(rows, idle.cols());
    for (Eigen::Index col = 0; col < idle.cols(); ++col) {
        const VectorXd loads = idle.col(col) * (scale / idle.col(col).lpNorm<Eigen::Infinity>());
        Eigen::Index row = 0;
        const auto append = [&](const Eigen::Vector3d& force, const Eigen::Vector3d& torque) {
            forces.col(col).segment<3>(row) = force;
            torques.col(col).segment<3>(row) = torque;
            row += 3;
        };
        const auto tree = plan.CalcJointReactions(context, &loads);
        for (std::size_t i = 0; i < tree.size(); ++i) {
            const auto& before = baseline[i];
            append(tree[i].force_in_world_newtons - before.force_in_world_newtons,
                   tree[i].torque_in_world_newton_metres - before.torque_in_world_newton_metres);
        }
        for (const auto& reaction : constraints.CalcReactions(component.context(), loads))
            append(reaction.force_in_world_newtons, reaction.torque_in_world_newton_metres);
        for (const auto& term : constraints.CalcCouplingLoads(loads)) {
            if (const auto* torque = std::get_if<Torque>(&term.load))
                torques(row, col) = torque->torque_newton_metres;
            else
                forces(row, col) = std::get<Force>(term.load).force_newtons;
            ++row;
        }
    }

    constexpr double kLongArm = 10.0, kShortArm = 0.1, kNegligible = 1e-6;
    const auto force = LargestShares(forces, torques, 1.0 / kLongArm);
    const auto torque = LargestShares(torques, forces, kShortArm);
    Eigen::Index row = 0;
    for (auto& wrench : result.spatial) {
        for (std::size_t axis = 0; axis < 3; ++axis, ++row) {
            wrench[axis] = force[row] <= kNegligible;
            wrench[axis + 3] = torque[row] <= kNegligible;
        }
    }
    // Each term contributes to just one of the two arrays.
    for (std::size_t i = 0; i < term_count; ++i, ++row)
        result.terms[i] = force[row] <= kNegligible && torque[row] <= kNegligible;
    return result;
}

}  // namespace orvd::vehicle_simulation::internal
