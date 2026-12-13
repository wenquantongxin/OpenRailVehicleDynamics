#include "newmark_coordinate_layout.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace orvd::integrators::internal {
namespace {

void RequirePositive(double value, const std::string& field) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Newmark configuration: " + field +
                                    " must be positive and finite");
    }
}

const auto& ScaleFamily(multibody_model::MechanicalCoordinateFamily family) {
    using enum multibody_model::MechanicalCoordinateFamily;
    switch (family) {
        case kTranslation: return newton_fields::kTranslation;
        case kAngle: return newton_fields::kAngle;
        case kQuaternion: return newton_fields::kQuaternion;
    }
    std::unreachable();
}

}  // namespace

void ValidateNewmarkConfiguration(const NewmarkConfiguration& configuration, int nz) {
    RequirePositive(configuration.nominal_step_size_seconds, "nominal_step_size_seconds");
    const auto& solver = configuration.nonlinear_solver;
    RequireValidNewtonIterationLimit(solver.maximum_iterations);
    const auto validate = [nz](const Eigen::VectorXd& scales, const char* field) {
        if (scales.size() != nz)
            throw NewtonParameterError("", field, " must have one entry per internal state");
        if (!scales.allFinite() || (scales.array() <= 0.0).any())
            throw NewtonParameterError("", field, " must be positive and finite");
    };
    validate(solver.internal_state_correction_scales, "internal_state_correction_scales");
    validate(solver.internal_state_residual_scales, "internal_state_residual_scales");
    validate(solver.internal_state_reference_scales, "internal_state_reference_scales");
}

NewmarkCoordinateLayout::NewmarkCoordinateLayout(const multibody_model::MultibodyModel& model, int nz)
    : nq_(model.num_generalized_positions()), nz_(nz), blocks_(model.coordinate_blocks()) {
    if (nq_ <= 0 || nz_ < 0 || nq_ > std::numeric_limits<int>::max() - nz_) {
        throw std::invalid_argument("Newmark coordinate layout: invalid coordinate or internal state size");
    }
}

NewmarkCoreConfiguration NewmarkCoordinateLayout::Expand(
    const NewmarkConfiguration& configuration,
    const Eigen::Ref<const Eigen::VectorXd>& reference_q) const {
    ValidateNewmarkConfiguration(configuration, nz_);
    if (reference_q.size() != nq_ || !reference_q.allFinite()) {
        throw std::invalid_argument("Newmark configuration: reference_q has invalid size or non-finite entries");
    }
    NewmarkCoreConfiguration result;
    result.step_size_seconds = configuration.nominal_step_size_seconds;
    auto& expanded = result.nonlinear_solver;
    const auto& solver = configuration.nonlinear_solver;
    expanded.maximum_iterations = solver.maximum_iterations;
    expanded.position_correction_scales.resize(nq_);
    expanded.velocity_correction_scales.resize(nq_);
    expanded.acceleration_residual_scales.resize(nq_);
    expanded.unknown_reference_scales.resize(nq_ + nz_);
    for (const auto& block : blocks_) {
        using namespace newton_fields;
        const auto coordinates = CoordinateFamilyOf(block.kind);
        const auto& family = ScaleFamily(coordinates);
        double factor = 1.0;
        if (coordinates == multibody_model::MechanicalCoordinateFamily::kQuaternion) {
            factor = reference_q.segment<4>(block.positions.start()).norm();
            RequirePositive(factor, "reference quaternion norm");
        }
        const auto& scales = solver.*family.member;
        if (!scales)
            throw NewtonParameterError(family.name, "", " scales are required");
        const auto put = [&](Eigen::VectorXd& target, const auto& field) {
            const double scaled = factor * ((*scales).*field.member);
            if (!std::isfinite(scaled) || scaled <= 0.0)
                throw NewtonParameterError(family.name, field.name, " must expand to a positive finite scale");
            target.segment(block.positions.start(), block.positions.size()).setConstant(scaled);
        };
        put(expanded.position_correction_scales, kPositionCorrection);
        put(expanded.velocity_correction_scales, kVelocityCorrection);
        put(expanded.acceleration_residual_scales, kAccelerationResidual);
        put(expanded.unknown_reference_scales, kAccelerationReference);
    }
    expanded.internal_state_correction_scales = solver.internal_state_correction_scales;
    expanded.internal_state_residual_scales = solver.internal_state_residual_scales;
    expanded.unknown_reference_scales.tail(nz_) = solver.internal_state_reference_scales;
    return result;
}

}  // namespace orvd::integrators::internal
