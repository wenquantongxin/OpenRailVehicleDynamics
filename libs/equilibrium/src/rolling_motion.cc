#include "rolling_motion.h"

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

#include "orvd/multibody_constraints/multibody_constraints.h"
#include "wheels.h"

namespace orvd::equilibrium {
namespace {

using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using internal::VehicleAtRest;
using multibody_model::MechanicalCoordinateBlock;
using multibody_model::MechanicalCoordinateKind;
using multibody_model::MultibodyEvaluationContext;
using multibody_model::MultibodyModel;
using multibody_model::RigidBodyHandle;

// From a road, which is level.
const Vector3d kUp = -Vector3d::UnitZ();

// A column of RollingMotion, with all turning in the world's axes.
struct Mode {
    VectorXd velocities;
    double speed;
    double speed_step;
    std::optional<std::size_t> setting_interface{};
};

VectorXd Turned(const MultibodyModel& model, const VectorXd& positions, VectorXd velocity,
                bool into_own_axes) {
    for (const auto& block : model.coordinate_blocks()) {
        if (block.kind != MechanicalCoordinateKind::kFreeQuaternion) continue;
        const auto q = positions.segment<4>(block.positions.start());
        const Eigen::Quaterniond world_from_body(q[0], q[1], q[2], q[3]);
        const Vector3d turning = velocity.segment<3>(block.velocities.start());
        velocity.segment<3>(block.velocities.start()) =
            (into_own_axes ? world_from_body.conjugate() : world_from_body) * turning;
    }
    return velocity;
}

// Calls `visit` for every free body with where its generalized velocities start: the three
// of its turning, then the three of its origin.
void VisitFreeBodies(const MultibodyModel& model, auto visit) {
    for (const auto& block : model.coordinate_blocks())
        if (block.kind == MechanicalCoordinateKind::kFreeQuaternion)
            visit(std::get<RigidBodyHandle>(block.owner), block.velocities.start());
}

// The bodies placed on the track run along it.
std::vector<Mode> RunAlongTrack(const VehicleAtRest& vehicle, double speed) {
    const auto& model = vehicle.assembled->model();
    const Vector3d direction = internal::CalcTrackDirection(vehicle.input, *vehicle.line);
    VectorXd forward = VectorXd::Zero(model.num_generalized_velocities());
    for (const auto& block : vehicle.input.blocks)
        for (const auto& placed : block.free_bodies)
            if (const auto* on_track = std::get_if<configuration::FreeBodyStartupState>(&placed)) {
                const auto body =
                    model.GetRigidBodyByName(configuration::SolverObjectName(on_track->body_name));
                forward.segment<3>(model.GetFreeBodyVelocityRange(body).start() + 3) = direction;
            }
    return {{std::move(forward), speed, 0.0}};
}

// All free bodies run, forward being where the x axis of the first one points.
std::vector<Mode> RunOnRoad(const VehicleAtRest& vehicle, const MultibodyEvaluationContext& context,
                            double speed) {
    const auto& model = vehicle.assembled->model();
    VectorXd forward = VectorXd::Zero(model.num_generalized_velocities());
    VectorXd left = forward, turning = forward;
    std::optional<multibody_model::RigidPose> first;
    VisitFreeBodies(model, [&](RigidBodyHandle body, int start) {
        const auto pose = model.CalcPoseInWorld(context, body);
        if (!first) first = pose;
        const Vector3d to_the_left = kUp.cross(first->rotation().col(0)).normalized();
        forward.segment<3>(start + 3) = to_the_left.cross(kUp);
        left.segment<3>(start + 3) = to_the_left;
        turning.segment<3>(start) = kUp;
        turning.segment<3>(start + 3) = kUp.cross(pose.translation() - first->translation());
    });
    // A step of 1 rad makes the turn take a sideways acceleration of g.
    const double turn = vehicle.input.gravitational_acceleration_meters_per_second_squared / speed;
    return {{std::move(forward), speed, 0.0},
            {std::move(left), 0.0, speed},
            {std::move(turning), 0.0, turn}};
}

// Discard cancellation at the scale of the velocities being combined, also
// when the motion left after taking out a stated speed is itself tiny.
constexpr double kRounding = 1e-9;

MatrixXd Rates(const MatrixXd& equations, const MatrixXd& motions, double scale = 0.0) {
    if (!equations.rows() || !motions.cols() || !motions.rows())
        return MatrixXd::Zero(equations.rows(), motions.cols());
    MatrixXd rates = equations * motions;
    const MatrixXd sizes = equations.cwiseAbs().rowwise().maxCoeff() *
                           motions.cwiseAbs().colwise().maxCoeff().cwiseMax(scale);
    // Keep a whole column for elimination. Rounding its entries separately
    // could break a relation between different equations.
    for (Eigen::Index i = 0; i < rates.cols(); ++i)
        if ((rates.col(i).array().abs() <= kRounding * sizes.col(i).array()).all())
            rates.col(i).setZero();
    return rates;
}

// All changes that leave the spatial velocity of every wheel intact, in a basis
// orthonormal in the mass metric. For M = L L^T the unit of change is L^T dv.
MatrixXd ChangesLeavingWheelsFixed(const MultibodyModel& model,
                                   const MultibodyEvaluationContext& context,
                                   const MatrixXd& wheel_motion) {
    const Eigen::Index size = wheel_motion.cols();
    MatrixXd mass(size, size);
    model.CalcGeneralizedMassMatrix(context, mass);
    const Eigen::LLT<MatrixXd> factor(mass);
    if (factor.info() != Eigen::Success)
        throw std::runtime_error("cannot determine the inertia for a running start");
    Eigen::ColPivHouseholderQR<MatrixXd> rows(factor.matrixL().solve(wheel_motion.transpose()));
    rows.setThreshold(kRounding);
    if (rows.rank() == size) return MatrixXd(size, 0);
    const MatrixXd basis = rows.householderQ() * MatrixXd::Identity(size, size);
    return factor.matrixU().solve(basis.rightCols(size - rows.rank()));
}

// Fit a motion by the change of least kinetic energy. Each fit leaves the next
// one only the directions in which it cannot disturb the equations already met.
class MotionFit {
  public:
    MotionFit(const MatrixXd& equations, MatrixXd& changes) : equations_(equations) {
        if (!equations.rows() || !changes.cols()) return;
        Eigen::CompleteOrthogonalDecomposition<MatrixXd> solve;
        solve.setThreshold(kRounding);
        MatrixXd effect = equations * changes;
        // A row may already be fixed. Do not promote its roundoff to a pivot,
        // or round away individual entries of a genuine change of basis.
        const double scale = changes.cwiseAbs().maxCoeff();
        for (Eigen::Index i = 0; i < effect.rows(); ++i)
            if (effect.row(i).isZero(kRounding * scale * equations.row(i).cwiseAbs().maxCoeff()))
                effect.row(i).setZero();
        solve.compute(effect);
        if (!solve.rank()) return;
        response_ = changes * solve.pseudoInverse();
        if (!solve.dimensionOfKernel()) {
            changes.resize(changes.rows(), 0);
            return;
        }
        // A P = Q [T 0] Z. The last columns of P Z^T span the kernel of A.
        const MatrixXd kernel = solve.colsPermutation() *
                                solve.matrixZ().transpose().rightCols(solve.dimensionOfKernel());
        changes = changes * kernel;
    }

    void Fit(VectorXd& motion, double scale = 0.0) const {
        if (!response_.size()) return;
        const VectorXd rates = Rates(equations_, motion, scale);
        if (!rates.isZero(0.0)) motion -= response_ * rates;
    }

    bool TryFit(VectorXd& motion, double scale) const {
        if (!equations_.rows()) return true;
        VectorXd fitted = motion;
        Fit(fitted, scale);
        if (!Rates(equations_, fitted, scale).isZero(kRounding)) return false;
        motion = std::move(fitted);
        return true;
    }

  private:
    const MatrixXd& equations_;
    MatrixXd response_;
};

struct Axle {
    const MechanicalCoordinateBlock* joint;
    Mode mode;
    Eigen::RowVectorXd spin;
    double stated_speed;
    VectorXd by_joints;
    bool follows{false};
    bool blocked{false};
};

// What cannot be fitted with the wheels fixed determines which wheels must
// turn together. Eliminate earlier speeds first so the last contact sets the rate.
void FitRolling(const MotionFit& fit, const MatrixXd& equations, std::vector<Axle>& axles) {
    if (!equations.rows()) return;
    std::vector<Axle*> active;
    for (auto& axle : axles)
        if (!axle.follows && !axle.blocked) active.push_back(&axle);
    std::ranges::stable_sort(active, {}, [](const Axle* a) { return a->mode.setting_interface; });

    const auto count = static_cast<Eigen::Index>(active.size());
    if (!count) return;
    MatrixXd rolling(equations.cols(), count);
    for (Eigen::Index i = 0; i < count; ++i) {
        auto velocity = active[static_cast<std::size_t>(i)]->mode.velocities;
        fit.Fit(velocity);
        rolling.col(i) = velocity;
    }
    MatrixXd rates = Rates(equations, rolling);
    MatrixXd speeds = MatrixXd::Identity(count, count);
    for (Eigen::Index i = 0; i < count; ++i) {
        Eigen::Index row;
        if (rates.col(i).cwiseAbs().maxCoeff(&row) <= kRounding) {
            active[static_cast<std::size_t>(i)]->mode.velocities = rolling.col(i);
            continue;
        }
        for (Eigen::Index j = i + 1; j < count; ++j) {
            if (std::abs(rates(row, j)) <= kRounding) continue;
            const double share = rates(row, j) / rates(row, i);
            rolling.col(j) -= share * rolling.col(i);
            speeds.col(j) -= share * speeds.col(i);
            rates.col(j) -= share * rates.col(i);
        }
        speeds.col(i).setZero();
        rates.row(row).setZero();
    }

    // The remaining columns give independent speeds. A zero row means this
    // axle cannot roll even together with others. Keep its previous motion:
    // joint rolling if closure failed, closed rolling if a spring must yield.
    for (Eigen::Index i = 0; i < count; ++i) {
        auto& axle = *active[static_cast<std::size_t>(i)];
        if (speeds.row(i).isZero(kRounding))
            axle.blocked = true;
        else
            axle.follows = speeds(i, i) == 0.0;
    }
}

}  // namespace

VectorXd internal::IntoOwnAxes(const MultibodyModel& model, const VectorXd& positions,
                               VectorXd velocity) {
    return Turned(model, positions, std::move(velocity), true);
}

VectorXd internal::IntoWorldAxes(const MultibodyModel& model, const VectorXd& positions,
                                 VectorXd velocity) {
    return Turned(model, positions, std::move(velocity), false);
}

internal::RollingMotion internal::CalcRollingMotion(
    const VehicleAtRest& vehicle, double speed_meters_per_second,
    const VectorXd* initial_other_velocities) {
    const auto& model = vehicle.assembled->model();
    const auto& system = vehicle.assembled->system();
    const auto multibody =
        system.GetMultibodyComponentView(*vehicle.context, system.multibody_component());
    const auto wheels = CollectWheels(vehicle.input);
    if (wheels.empty()) throw std::invalid_argument("a run needs wheels on rails or on a road");
    const bool on_road = HasTyres(vehicle.input);
    auto modes = on_road ? RunOnRoad(vehicle, multibody.context(), speed_meters_per_second)
                         : RunAlongTrack(vehicle, speed_meters_per_second);

    const int nv = model.num_generalized_velocities();
    MatrixXd turning(3 * model.num_rigid_bodies(), nv), angular(3, nv), linear(3, nv);
    const auto calc_turning_of = [&](const std::string& body_name) {
        const auto body = model.GetRigidBodyByName(configuration::SolverObjectName(body_name));
        model.CalcRigidBodyPointSpatialVelocityJacobianRelativeToWorldExpressedInWorld(
            multibody.context(), body, Vector3d::Zero(), &angular, &linear);
        return body;
    };
    Eigen::Index row = 0;
    for (const auto& block : vehicle.input.blocks)
        for (const auto& body : block.mechanics.rigid_bodies) {
            calc_turning_of(body.name);
            turning.middleRows<3>(row) = angular;
            row += 3;
        }
    const auto count_bodies_turned_by = [&](const MechanicalCoordinateBlock& block) {
        int count = 0;
        for (Eigen::Index r = 0; r < turning.rows(); r += 3)
            count += !turning.block(r, block.velocities.start(), 3, block.velocities.size())
                          .isZero(0.0);
        return count;
    };

    std::vector<Axle> axles;
    MatrixXd wheel_motion(6 * static_cast<Eigen::Index>(wheels.size()), nv);
    // The wheels on rails come first, in the order of the interfaces of the contact plan.
    for (std::size_t index = 0; index < wheels.size(); ++index) {
        const auto& wheel = wheels[index];
        const auto on_rails = wheel.nominal_radius_meters ? std::optional(index) : std::nullopt;
        const auto body = calc_turning_of(wheel.body_name);
        const auto wheel_row = 6 * static_cast<Eigen::Index>(index);
        wheel_motion.middleRows<3>(wheel_row) = angular;
        wheel_motion.middleRows<3>(wheel_row + 3) = linear;
        const auto pose = model.CalcPoseInWorld(multibody.context(), body);
        const Vector3d axle = pose.rotation() * wheel.axle;

        // Of the joints and the free body that turn a wheel, it rolls in the one that turns
        // the fewest bodies. The others keep still, and so do all other free bodies.
        const MechanicalCoordinateBlock* own = nullptr;
        MatrixXd by_others = turning;
        for (const auto& block : model.coordinate_blocks()) {
            const int start = block.velocities.start(), size = block.velocities.size();
            const bool turns_wheel = !angular.middleCols(start, size).isZero(0.0);
            if (turns_wheel || std::holds_alternative<RigidBodyHandle>(block.owner))
                by_others.middleCols(start, size).setZero();
            if (turns_wheel &&
                (!own || count_bodies_turned_by(block) < count_bodies_turned_by(*own)))
                own = &block;
        }
        // Wheels on one axle roll as one.
        if (!own) continue;
        if (const auto known = std::ranges::find(axles, own, &Axle::joint); known != axles.end()) {
            if (on_rails) known->mode.setting_interface = on_rails;
            continue;
        }
        VectorXd rolling = VectorXd::Zero(nv);
        if (const int start = own->velocities.start();
            own->kind == MechanicalCoordinateKind::kFreeQuaternion)
            rolling.segment<3>(start) = axle;
        else
            rolling[start] = std::copysign(1.0, axle.dot(angular.col(start)));
        // Use the other joints to keep the rest from turning as far as possible.
        rolling += by_others.completeOrthogonalDecomposition().solve(-turning * rolling).eval();

        // What a wheel turns about the vertical on a road may be the turning of the vehicle.
        Vector3d across = axle;
        if (on_road) across.z() = 0.0;
        const double stated = across.dot(angular * vehicle.stated_velocities) / across.dot(axle);
        const double speed =
            speed_meters_per_second /
            wheel.nominal_radius_meters.value_or(kUp.dot(pose.translation()));
        axles.push_back({own,
                         {rolling, speed, speed, on_rails},
                         across.transpose() * angular / across.dot(axle),
                         stated,
                         std::move(rolling)});
    }

    MatrixXd closure(0, nv), elastic(0, nv);
    if (const auto* constraints = system.constraints()) {
        auto& workspace = *multibody.constraint_workspace();
        constraints->CalcEquations(multibody.context(), workspace);
        closure = workspace.velocity_jacobian();
    }
    if (const auto* forces = system.force_plan())
        elastic = forces->CalcElasticDeformationJacobian(multibody.context());

    MatrixXd changes;
    if (nv && (closure.rows() || elastic.rows()))
        changes = ChangesLeavingWheelsFixed(model, multibody.context(), wheel_motion);
    const MotionFit close(closure, changes);
    const MotionFit keep_shape(elastic, changes);
    FitRolling(close, closure, axles);
    FitRolling(keep_shape, elastic, axles);

    const VectorXd& positions = vehicle.context->generalized_positions();
    VectorXd other_velocities;
    if (initial_other_velocities) {
        other_velocities = IntoWorldAxes(model, positions, *initial_other_velocities);
    } else {
        other_velocities = vehicle.stated_velocities;
        // Take out the stated speeds in the very modes that will carry the new ones.
        // For dependent wheels take out only the difference still left.
        for (const auto& axle : axles) {
            if (axle.follows) continue;
            other_velocities -= axle.stated_speed * axle.mode.velocities;
        }
        for (const auto& axle : axles)
            if (axle.follows)
                other_velocities -= axle.spin.dot(other_velocities) * axle.by_joints;

        VisitFreeBodies(model, [&](RigidBodyHandle, int start) {
            auto running = other_velocities.segment<3>(start + 3);
            if (on_road) {
                running.head<2>().setZero();
                other_velocities[start + 2] = 0.0;
            } else {
                const Vector3d forward = modes.front().velocities.segment<3>(start + 3);
                running -= forward.dot(running) * forward;
            }
        });
    }
    for (auto& axle : axles) {
        if (axle.follows) continue;
        auto& mode = axle.mode;
        // The step limit applies to the fastest component of the whole motion.
        mode.speed_step *= std::max(1.0, mode.velocities.lpNorm<Eigen::Infinity>());
        modes.push_back(std::move(mode));
    }

    // No wheel speed is left to combine here. Keep each fit only if it
    // satisfies all its equations, in the same order as for rolling.
    const double scale = nv ? vehicle.stated_velocities.lpNorm<Eigen::Infinity>() : 0.0;
    if (close.TryFit(other_velocities, scale)) keep_shape.TryFit(other_velocities, scale);

    const auto count = static_cast<Eigen::Index>(modes.size());
    RollingMotion motion{
        .speed_meters_per_second = speed_meters_per_second,
        .modes = MatrixXd(nv, count),
        .speeds = VectorXd(count),
        .speed_steps = VectorXd(count),
        .other_velocities = IntoOwnAxes(model, positions, std::move(other_velocities)),
        .setting_interfaces = {}};
    for (Eigen::Index i = 0; i < count; ++i) {
        auto& mode = modes[static_cast<std::size_t>(i)];
        motion.modes.col(i) = IntoOwnAxes(model, positions, std::move(mode.velocities));
        motion.speeds[i] = mode.speed;
        motion.speed_steps[i] = mode.speed_step;
        motion.setting_interfaces.push_back(mode.setting_interface);
    }
    return motion;
}

VectorXd internal::CalcTurningAccelerations(const VehicleAtRest& vehicle, const VectorXd& speeds,
                                            const VectorXd& velocities) {
    VectorXd accelerations = VectorXd::Zero(velocities.size());
    const Vector3d turning = speeds[2] * kUp;
    VisitFreeBodies(vehicle.assembled->model(), [&](RigidBodyHandle, int start) {
        for (const int part : {start, start + 3})
            accelerations.segment<3>(part) = turning.cross(Vector3d(velocities.segment<3>(part)));
    });
    return accelerations;
}

}  // namespace orvd::equilibrium
