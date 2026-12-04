#include "newmark_coordinate_layout.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace orvd::integrators::internal {
namespace {

void RequirePositive(double value, const std::string& field) {
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Newmark configuration: " + field +
                                    " must be positive and finite");
    }
}

}  // namespace

void ValidateNewmarkConfiguration(const NewmarkConfiguration& configuration, int series_force_state_count) {
    RequirePositive(configuration.nominal_step_size_seconds, "nominal_step_size_seconds");
    RequireValidNewtonParameters(configuration.nonlinear_solver, series_force_state_count != 0);
}

NewmarkCoordinateLayout::NewmarkCoordinateLayout(
    const multibody_model::MultibodyModel& model, int series_force_state_size)
    : nq_(model.num_generalized_positions()), nz_(series_force_state_size) {
    if (nq_ <= 0 || nz_ < 0 || nq_ > std::numeric_limits<int>::max() - nz_) {
        throw std::invalid_argument("Newmark coordinate layout: invalid coordinate or series-force size");
    }
    std::vector<bool> covered(nq_, false);
    const auto add = [&](int start, int size, Family family) {
        if (size < 0 || start < 0 || start > nq_ - size) {
            throw std::invalid_argument("Newmark coordinate layout: coordinate range is outside [0,nq)");
        }
        for (int i = start; i < start + size; ++i) {
            if (covered[i]) {
                throw std::invalid_argument("Newmark coordinate layout: overlapping coordinate ranges");
            }
            covered[i] = true;
        }
        if (size != 0) blocks_.push_back({start, size, family});
    };
    for (int i = 0; i < model.num_rigid_bodies(); ++i) {
        const auto body = model.GetRigidBody(i);
        if (!model.IsFreeBody(body)) continue;
        const auto range = model.GetFreeBodyPositionRange(body);
        if (range.size() != 7) {
            throw std::invalid_argument("Newmark coordinate layout: unsupported free-body range");
        }
        add(range.start(), 4, Family::kQuaternion);
        add(range.start() + 4, 3, Family::kTranslation);
    }
    using multibody_model::JointType;
    for (int i = 0; i < model.num_joints(); ++i) {
        const auto joint = model.GetJoint(i);
        const auto range = model.GetJointPositionRange(joint);
        const auto type = model.GetJointType(joint);
        Family family;
        int expected_size;
        switch (type) {
            case JointType::kRevolute: family = Family::kAngle; expected_size = 1; break;
            case JointType::kPrismatic: family = Family::kTranslation; expected_size = 1; break;
            case JointType::kBallRpy: family = Family::kAngle; expected_size = 3; break;
            case JointType::kWeld: family = Family::kAngle; expected_size = 0; break;
            default: throw std::invalid_argument("Newmark coordinate layout: unknown joint type");
        }
        if (range.size() != expected_size) {
            throw std::invalid_argument("Newmark coordinate layout: joint type and coordinate range disagree");
        }
        add(range.start(), range.size(), family);
    }
    for (bool present : covered) {
        if (!present) throw std::invalid_argument("Newmark coordinate layout: incomplete coordinate coverage");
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
        const IntegrationParameterField<NewmarkNewtonConfiguration, CoordinateNewtonScales>* family;
        double factor = 1.0;
        switch (block.family) {
            case Family::kTranslation: family = &kTranslation; break;
            case Family::kAngle: family = &kAngle; break;
            case Family::kQuaternion:
                family = &kQuaternion;
                factor = reference_q.segment<4>(block.start).norm();
                RequirePositive(factor, "reference quaternion norm");
                break;
            default: throw std::logic_error("unknown Newmark coordinate family");
        }
        const auto& scales = solver.*family->member;
        const auto put = [&](Eigen::VectorXd& target, const auto& field) {
            const double scaled = factor * (scales.*field.member);
            RequirePositive(scaled, std::string("expanded ") + family->name + "." + field.name);
            target.segment(block.start, block.size).setConstant(scaled);
        };
        put(expanded.position_correction_scales, kPositionCorrection);
        put(expanded.velocity_correction_scales, kVelocityCorrection);
        put(expanded.acceleration_residual_scales, kAccelerationResidual);
        put(expanded.unknown_reference_scales, kAccelerationReference);
    }
    expanded.internal_state_correction_scales = Eigen::VectorXd::Constant(nz_, solver.force.correction);
    expanded.internal_state_residual_scales = Eigen::VectorXd::Constant(nz_, solver.force.residual);
    expanded.unknown_reference_scales.tail(nz_).setConstant(solver.force.reference);
    return result;
}

}  // namespace orvd::integrators::internal
