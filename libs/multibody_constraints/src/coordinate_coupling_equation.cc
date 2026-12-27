#include "orvd/multibody_constraints/multibody_constraints.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace orvd::multibody_constraints {

using multibody_model::JointType;
using multibody_model::MultibodyEvaluationContext;

MultibodyConstraints::ResolvedCoupling MultibodyConstraints::Resolve(
    CoordinateCouplingConstraint stated, const MultibodyEvaluationContext&) {
    const auto invalid = [&](const std::string& reason) {
        return std::invalid_argument(
            std::format("multibody constraints: '{}' {}", stated.name, reason));
    };
    ResolvedCoupling coupling{};
    coupling.terms.reserve(stated.terms.size());
    double scale = 0.0;
    for (const auto& [joint, coefficient] : stated.terms) {
        std::string_view name;
        try {
            name = model_->GetJointName(joint);
        } catch (const std::invalid_argument& error) {
            throw invalid(std::format("term {}: {}", coupling.terms.size() + 1, error.what()));
        }
        const auto type = model_->GetJointType(joint);
        if (type != JointType::kRevolute && type != JointType::kPrismatic)
            throw invalid(std::format("needs a revolute or prismatic joint instead of '{}'", name));
        if (std::ranges::contains(coupling.terms, joint, &ResolvedCoupling::Term::joint))
            throw invalid(std::format("names joint '{}' more than once", name));
        if (!std::isfinite(coefficient))
            throw invalid(std::format("needs a finite coefficient for joint '{}'", name));
        if (std::abs(coefficient) > std::abs(scale)) scale = coefficient;
        coupling.terms.push_back({joint, type, model_->GetJointPositionRange(joint).start(),
                                  model_->GetJointVelocityRange(joint).start(), coefficient});
    }
    if (scale == 0.0) throw invalid("needs at least one nonzero coefficient");

    const auto representable = [](double value, double normalized) {
        return std::isfinite(normalized) && (normalized != 0.0 || value == 0.0);
    };
    coupling.constant = stated.constant / scale;
    if (!representable(stated.constant, coupling.constant))
        throw invalid("needs a finite constant representable after normalization");
    double squares = 0.0;
    for (auto& term : coupling.terms) {
        const double coefficient = term.coefficient / scale;
        if (!representable(term.coefficient, coefficient))
            throw invalid(std::format("loses the coefficient of '{}' after normalization",
                                      model_->GetJointName(term.joint)));
        term.coefficient = coefficient;
        squares += coefficient * coefficient;
    }
    coupling.row_norm = std::sqrt(squares);
    // Allow for products and additions and for rounding the normalized coefficients and constant.
    const double operations = 2.0 * static_cast<double>(coupling.terms.size()) + 2.0;
    const double error = operations * std::numeric_limits<double>::epsilon();
    coupling.rounding_factor = error / (1.0 - error);
    equation_names_.push_back(std::move(stated.name));
    ++coupling_count_;
    return coupling;
}

void MultibodyConstraints::CalcRows(const ResolvedCoupling& coupling, EquationRows rows,
                                    const MultibodyEvaluationContext& context,
                                    ConstraintWorkspace& workspace, Purpose) const {
    const int row = rows.first;
    const auto& positions = context.generalized_positions();
    double error = -coupling.constant;
    double magnitude = std::abs(coupling.constant);
    auto jacobian = workspace.velocity_jacobian_.row(row);
    jacobian.setZero();
    for (const auto& term : coupling.terms) {
        const double value = term.coefficient * positions[term.position];
        error += value;
        magnitude += std::abs(value);
        jacobian[term.velocity] = term.coefficient;
    }
    workspace.position_errors_[row] = error;
    workspace.rounding_errors_[row] = 1e-13 + coupling.rounding_factor * magnitude;
    workspace.largest_row_sizes_[row] = coupling.row_norm;
    workspace.acceleration_biases_[row] = 0.0;
}

void MultibodyConstraints::SetEquationScales(const ResolvedCoupling&, EquationRows rows,
                                             const MultibodyEvaluationContext&,
                                             ConstraintWorkspace& workspace,
                                             IndependenceAtStart& start) const {
    Eigen::VectorXd row = workspace.velocity_jacobian_.row(rows.first).transpose();
    start.squared_speeds.matrixL().solveInPlace(row);
    start.equation_scales[rows.first] = 1.0 / row.stableNorm();
}

}  // namespace orvd::multibody_constraints
