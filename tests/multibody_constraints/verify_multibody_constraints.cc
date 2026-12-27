#include "orvd/multibody_constraints/multibody_constraints.h"

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "orvd/multibody_constraints/constraint_failure.h"
#include "rectangular_bricard.h"

namespace {

using namespace orvd::multibody_constraints;
using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector3d;
using Eigen::VectorXd;
using orvd::multibody_model::AppliedBodyWrench;
using orvd::multibody_model::AppliedPrismaticJointForce;
using orvd::multibody_model::AppliedRevoluteJointTorque;
using orvd::multibody_model::FrameHandle;
using orvd::multibody_model::JointHandle;
using orvd::multibody_model::MultibodyEvaluationContext;
using orvd::multibody_model::MultibodyModel;
using orvd::multibody_model::RigidBodyHandle;
using orvd::multibody_model::WorldFrameOwner;
using orvd::multibody_runtime::FixedFramePoseParameters;
using orvd::multibody_runtime::RigidBodyInertiaParameters;

int failure_count = 0;

void Expect(bool condition, const std::string& description) {
    if (condition) return;
    std::printf("FAIL %s\n", description.c_str());
    ++failure_count;
}

void ExpectNear(const MatrixXd& actual, const MatrixXd& expected, double tolerance,
                const std::string& description) {
    const double difference = (actual - expected).lpNorm<Eigen::Infinity>();
    const bool is_near = actual.allFinite() && difference <= tolerance;
    if (!is_near) std::printf("  differs by %.1e\n", difference);
    Expect(is_near, description);
}

template <typename Failure>
void ExpectThrows(const auto& call, std::span<const char* const> parts, const char* description) {
    std::string message = "nothing was thrown";
    try {
        call();
    } catch (const Failure& failure) {
        message = failure.what();
        bool has_all = true;
        for (const char* part : parts) has_all = has_all && message.find(part) != std::string::npos;
        if (has_all) return;
    }
    std::printf("  %s\n", message.c_str());
    Expect(false, description);
}

class RandomNumbers {
  public:
    explicit RandomNumbers(unsigned seed) : generator_(seed) {}
    double Between(double low, double high) {
        return std::uniform_real_distribution<double>(low, high)(generator_);
    }
    VectorXd Vector(int size) {
        VectorXd values(size);
        for (double& value : values) value = Between(-1.0, 1.0);
        return values;
    }
    FixedFramePoseParameters Pose() {
        const Eigen::AngleAxisd turn(Between(0.0, 3.0), Vector3d(Vector(3)).normalized());
        return {turn.toRotationMatrix(), Vector(3)};
    }
    // A brick whose centre of mass lies away from the origin of its frame.
    RigidBodyInertiaParameters Inertia() {
        const double mass = std::exp(Between(-1.0, 3.0));
        const Vector3d center = 0.3 * Vector(3);
        const Vector3d sides(Between(0.2, 1.0), Between(0.2, 1.0), Between(0.2, 1.0));
        const Vector3d squares = sides.cwiseAbs2() / 12.0;
        const Matrix3d axes = Pose().R_PF;
        const Vector3d central(squares.y() + squares.z(), squares.z() + squares.x(),
                               squares.x() + squares.y());
        const Matrix3d unit = axes * central.asDiagonal() * axes.transpose() +
                              center.squaredNorm() * Matrix3d::Identity() -
                              center * center.transpose();
        return {mass, center, unit.diagonal(), {unit(0, 1), unit(0, 2), unit(1, 2)}};
    }

  private:
    std::mt19937 generator_;
};

// Turns that stay free leave the equations met. A small turn that is held shows as its angle, about
// the axis of the first frame that it goes about.
void CheckWhatIsHeld() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("body", RandomNumbers(1).Inertia());
    model.DeclareFreeBody(body);
    model.Finalize();
    auto context = model.CreateDefaultContext();
    const auto calc_errors = [&](HeldRotation held, const Matrix3d& turn) -> VectorXd {
        const MultibodyConstraints constraints(
            model, {FramePairConstraint{"held", model.world_frame(), model.body_frame(body), {},
                                        held}});
        ConstraintWorkspace workspace(constraints);
        VectorXd positions = context->generalized_positions();
        const Eigen::Quaterniond quaternion(turn);
        positions.head<4>() << quaternion.w(), quaternion.vec();
        model.SetGeneralizedPositions(context.get(), positions);
        constraints.CalcEquations(*context, workspace);
        return workspace.position_errors();
    };
    const auto about = [](int axis, double angle) {
        return Eigen::AngleAxisd(angle, Vector3d::Unit(axis)).toRotationMatrix();
    };
    constexpr double small = 1e-6;
    using enum HeldRotation;
    ExpectNear(calc_errors(kZAxesParallel, about(2, 0.9)), VectorXd::Zero(2), 1e-15,
               "parallel z axes turn about z");
    ExpectNear(calc_errors(kFirstXPerpendicularToSecondY, about(0, 0.4) * about(1, 0.7)),
               VectorXd::Zero(1), 1e-15, "a universal joint turns about its first x and second y");
    ExpectNear(calc_errors(kFirstXPerpendicularToSecondY, about(2, small)),
               VectorXd::Constant(1, small), 1e-12, "a universal joint does not turn about z");
    for (int axis = 0; axis < 3; ++axis) {
        ExpectNear(calc_errors(kEverything, about(axis, small)), small * Vector3d::Unit(axis),
                   1e-12, "every turn is held");
        if (axis < 2)
            ExpectNear(calc_errors(kZAxesParallel, about(axis, small)),
                       small * Eigen::Vector2d::Unit(axis), 1e-12, "parallel z axes do not tilt");
    }

    // Held altogether, a body that follows is turned back from any angle, though the sines that
    // hold it also vanish half a turn off. There it does not pass for closed.
    const MultibodyConstraints constraints(
        model, {FramePairConstraint{"held", model.world_frame(), model.body_frame(body), {},
                                    kEverything}});
    ConstraintWorkspace workspace(constraints);
    const auto assemble = [&](const Matrix3d& turn, std::span<const CoordinateOwner> followers) {
        VectorXd positions = context->generalized_positions();
        const Eigen::Quaterniond quaternion(turn);
        positions.head<4>() << quaternion.w(), quaternion.vec();
        model.SetGeneralizedPositions(context.get(), positions);
        constraints.AssemblePositions(followers, *context, workspace);
    };
    const std::array<CoordinateOwner, 1> follows{body};
    assemble(about(2, 2.5) * about(0, 0.4), follows);
    ExpectNear(context->generalized_positions().head<4>().cwiseAbs(), Eigen::Vector4d::UnitX(),
               1e-13, "a body held altogether is turned back from beyond a quarter turn");
    ExpectThrows<StartOffConstraints>(
        [&] { assemble(about(2, std::numbers::pi), {}); },
        std::array{"leave open 'held about z' by 3.14e+00", "no closed position was found"},
        "half a turn off is not closed");
    ExpectThrows<StartOffConstraints>(
        [&] { assemble(about(2, 0.5 * std::numbers::pi), {}); },
        std::array{"leave open 'held about z' by 1.57e+00", "no closed position was found"},
        "a quarter turn off is open, and no equation that says nothing");

    // A spin is stated about the axes of its body. Whether fitting it is rounding goes by how
    // long the change is, not by its parts along the axes of the world.
    const MultibodyConstraints upright(
        model, {FramePairConstraint{"held", model.world_frame(), model.body_frame(body), {},
                                    kZAxesParallel}});
    ConstraintWorkspace upright_workspace(upright);
    VectorXd positions = context->generalized_positions();
    positions.head<4>() = Eigen::Vector4d::UnitX();
    VectorXd velocities = VectorXd::Zero(6);
    velocities.head<2>().setConstant(0.00085);
    model.SetGeneralizedState(context.get(), positions, velocities);
    ExpectThrows<StartOffConstraints>(
        [&] { upright.AssembleVelocities({}, *context, upright_workspace); },
        std::array{"the turning of body 'body' would have to change", "by 1.2"},
        "two parts of a spin that are rounding each are not rounding together");
}

// Along any motion the equations change at the rates that their Jacobian and biases state, closed
// or not: by central differences between two free bodies in arbitrary places.
void CheckRatesOfEveryHeldDirection() {
    RandomNumbers random(1);
    MultibodyModel model;
    std::array<FrameHandle, 2> frames;
    for (const std::size_t i : {0, 1}) {
        const auto body = model.AddRigidBody("body" + std::to_string(i), random.Inertia());
        model.DeclareFreeBody(body);
        frames[i] = model.AddFixedFrame("frame" + std::to_string(i), body, random.Pose());
    }
    model.Finalize();
    auto context = model.CreateDefaultContext();
    const auto check = [&](const Constraint& constraint, const std::string& what) {
        const MultibodyConstraints constraints(model, {constraint});
        ConstraintWorkspace workspace(constraints);
        VectorXd positions = random.Vector(model.num_generalized_positions());
        const VectorXd velocities = 3.0 * random.Vector(model.num_generalized_velocities());
        const VectorXd accelerations = 5.0 * random.Vector(model.num_generalized_velocities());
        VectorXd rates(positions.size()), second_rates(positions.size());
        model.SetGeneralizedState(context.get(), positions, velocities);
        model.MapGeneralizedVelocitiesToPositionDerivatives(*context, velocities, &rates);
        model.MapGeneralizedVelocityDerivativesToPositionSecondDerivatives(*context, accelerations,
                                                                           &second_rates);
        constraints.CalcEquations(*context, workspace);
        const VectorXd here = workspace.position_errors();
        const VectorXd first_rate = workspace.velocity_jacobian() * velocities;
        const VectorXd second_rate =
            workspace.velocity_jacobian() * accelerations + workspace.acceleration_biases();
        constexpr double step = 1e-4;
        std::array<VectorXd, 2> beside;
        for (const int side : {0, 1}) {
            const double time = side == 0 ? -step : step;
            model.SetGeneralizedPositions(
                context.get(), positions + time * rates + 0.5 * time * time * second_rates);
            constraints.CalcEquations(*context, workspace);
            beside[static_cast<std::size_t>(side)] = workspace.position_errors();
        }
        ExpectNear(first_rate, (beside[1] - beside[0]) / (2.0 * step), 1e-5, "first rate, " + what);
        ExpectNear(second_rate, (beside[1] - 2.0 * here + beside[0]) / (step * step), 1e-4,
                   "second rate, " + what);
    };
    check(FramePairConstraint{"origins", frames[0], frames[1], {true, true, true}}, "origins");
    check(FramePairConstraint{"universal", frames[0], frames[1], {},
                              HeldRotation::kFirstXPerpendicularToSecondY},
          "x perpendicular to y");
    const FramePairConstraint parallel{"revolute", frames[0], frames[1], {},
                                       HeldRotation::kZAxesParallel};
    check(parallel, "z axes parallel");
    check(FramePairConstraint{"weld", frames[0], frames[1], {}, HeldRotation::kEverything},
          "all axes parallel");
    const DistanceConstraint link{"link", frames[0], frames[1], 1.3};
    check(link, "distance");

    // The same pair of off-centre points, in either order. A positive multiplier pushes them
    // apart. With a two-row constraint before the distance, also check the load of every row.
    const Vector3d offset = model.CalcPoseInWorld(*context, frames[1]).translation() -
                            model.CalcPoseInWorld(*context, frames[0]).translation();
    const MultibodyConstraints both(model, {parallel, link});
    ConstraintWorkspace workspace(both);
    both.CalcEquations(*context, workspace);
    Expect(std::abs(workspace.position_errors()[2] - (offset.norm() - 1.3)) < 1e-14,
           "distance error in metres");
    const Vector3d multipliers(2.0, -1.0, 3.0);
    const auto forces = both.CalcReactions(*context, multipliers);
    ExpectNear(forces[1].force_in_world_newtons, 3.0 * offset.normalized(), 1e-14,
               "positive means compression");
    ExpectNear(forces[1].torque_in_world_newton_metres, Vector3d::Zero(), 0.0, "no couple");
    std::vector<AppliedBodyWrench> loads;
    std::vector<AppliedRevoluteJointTorque> torques;
    std::vector<AppliedPrismaticJointForce> forces_at_joints;
    both.AppendAppliedLoads(*context, multipliers, loads, torques, forces_at_joints);
    Expect(torques.empty() && forces_at_joints.empty(), "spatial reactions load only the bodies");
    VectorXd generalized(model.num_generalized_velocities());
    model.CalcBodyWrenchAppliedGeneralizedForces(*context, loads, generalized);
    ExpectNear(generalized, workspace.velocity_jacobian().transpose() * multipliers, 1e-13,
               "virtual work of both constraints");
    for (std::size_t i : {0, 1}) {
        const auto point = model.CalcFrameOriginAsBodyFixedPoint(*context, frames[i]);
        ExpectNear(loads[loads.size() - 2 + i].point_position_in_body_frame_meters,
                   point->position_in_body_frame_meters, 0.0, "each force at its own end");
    }
    const MultibodyConstraints forward(model, {link});
    const MultibodyConstraints reverse(
        model, {DistanceConstraint{"reverse", frames[1], frames[0], link.distance_meters}});
    ConstraintWorkspace original(forward), exchanged(reverse);
    VectorXd a = random.Vector(model.num_generalized_velocities());
    VectorXd b = a;
    forward.ApplyConstraintForces(*context, original, a);
    reverse.ApplyConstraintForces(*context, exchanged, b);
    ExpectNear(a, b, 1e-12, "exchanging ends preserves acceleration");
    const auto first = forward.CalcReactions(*context, original.multipliers());
    const auto second = reverse.CalcReactions(*context, exchanged.multipliers());
    ExpectNear(first[0].force_in_world_newtons, -second[0].force_in_world_newtons, 1e-12,
               "exchanging ends reverses the force");
}

// A tree of bodies, and the same bodies all free with every joint restated as a constraint. Under
// the same loads they accelerate alike, and the constraints react like the joints.
void CheckJointsRestatedAsConstraints(unsigned seed) {
    RandomNumbers random(seed);
    constexpr int kBodyCount = 7;
    MultibodyModel tree, loose;
    std::vector<RigidBodyHandle> tree_bodies, loose_bodies;
    std::vector<Constraint> restated;
    for (int i = 0; i < kBodyCount; ++i) {
        const std::string name = std::to_string(i);
        const auto inertia = random.Inertia();
        tree_bodies.push_back(tree.AddRigidBody("body" + name, inertia));
        loose_bodies.push_back(loose.AddRigidBody("body" + name, inertia));
        loose.DeclareFreeBody(loose_bodies.back());
        const int parent = static_cast<int>(random.Between(0.0, i + 1.0)) - 1;  // -1: the world.
        const auto on_parent = random.Pose(), on_body = random.Pose();
        const auto add_frames = [&](MultibodyModel& model,
                                    const std::vector<RigidBodyHandle>& bodies) {
            orvd::multibody_model::FixedFrameOwner owner = WorldFrameOwner{};
            if (parent >= 0) owner = bodies[static_cast<std::size_t>(parent)];
            return std::pair{model.AddFixedFrame("first" + name, owner, on_parent),
                             model.AddFixedFrame("second" + name, bodies.back(), on_body)};
        };
        const auto [first, second] = add_frames(tree, tree_bodies);
        const auto [loose_first, loose_second] = add_frames(loose, loose_bodies);
        FramePairConstraint constraint{"joint" + name, loose_first, loose_second};
        const Vector3d z = Vector3d::UnitZ();
        switch (i % 4) {
            case 0:
                tree.AddRevoluteJoint(constraint.name, first, second, z, 0.0);
                constraint.origins_held_along = {true, true, true};
                constraint.held_rotation = HeldRotation::kZAxesParallel;
                break;
            case 1:
                tree.AddPrismaticJoint(constraint.name, first, second, z, 0.0);
                constraint.origins_held_along = {true, true, false};
                constraint.held_rotation = HeldRotation::kEverything;
                break;
            case 2:
                tree.AddBallRpyJoint(constraint.name, first, second, Vector3d::Zero());
                constraint.origins_held_along = {true, true, true};
                break;
            case 3:
                tree.AddWeldJoint(constraint.name, first, second);
                constraint.origins_held_along = {true, true, true};
                constraint.held_rotation = HeldRotation::kEverything;
                break;
        }
        restated.push_back(constraint);
    }
    for (MultibodyModel* model : {&tree, &loose}) {
        model->SetGravityVector({0.0, 0.0, 9.81});
        model->Finalize();
    }

    auto tree_context = tree.CreateDefaultContext(), loose_context = loose.CreateDefaultContext();
    tree.SetGeneralizedState(tree_context.get(), random.Vector(tree.num_generalized_positions()),
                             2.0 * random.Vector(tree.num_generalized_velocities()));
    VectorXd positions(loose.num_generalized_positions());
    VectorXd velocities(loose.num_generalized_velocities());
    std::vector<AppliedBodyWrench> tree_loads, loose_loads;
    for (std::size_t i = 0; i < tree_bodies.size(); ++i) {
        const auto pose = tree.CalcPoseInWorld(*tree_context, tree_bodies[i]);
        const auto velocity = tree.CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld(
            *tree_context, tree_bodies[i]);
        const Eigen::Quaterniond turn(pose.rotation());
        positions.segment<7>(loose.GetFreeBodyPositionRange(loose_bodies[i]).start())
            << turn.w(), turn.vec(), pose.translation();
        velocities.segment<6>(loose.GetFreeBodyVelocityRange(loose_bodies[i]).start())
            << velocity.angular_velocity_radians_per_second(),
            velocity.translational_velocity_at_frame_origin_meters_per_second();
        const Vector3d point = random.Vector(3), torque = 5.0 * random.Vector(3),
                       force = 50.0 * random.Vector(3);
        tree_loads.push_back({tree_bodies[i], point, tree.world_frame(), torque, force});
        loose_loads.push_back({loose_bodies[i], point, loose.world_frame(), torque, force});
    }
    loose.SetGeneralizedState(loose_context.get(), positions, velocities);

    const MultibodyConstraints constraints(loose, restated);
    ConstraintWorkspace workspace(constraints);
    constraints.RequireIndependentEquations(*loose_context, workspace);
    ExpectNear(workspace.position_errors(), VectorXd::Zero(constraints.equation_count()), 1e-13,
               "where the joints hold, the constraints are met");

    auto tree_storage = tree.CreateForwardDynamicsWorkspace();
    auto loose_storage = loose.CreateForwardDynamicsWorkspace();
    VectorXd of_tree(tree.num_generalized_velocities()), of_loose(velocities.size());
    tree.CalcGeneralizedVelocityDerivatives(*tree_context, tree_loads, {}, {}, *tree_storage,
                                            of_tree);
    loose.CalcGeneralizedVelocityDerivatives(*loose_context, loose_loads, {}, {}, *loose_storage,
                                             of_loose);
    constraints.ApplyConstraintForces(*loose_context, workspace, of_loose);
    std::array<MatrixXd, 4> spatial;
    spatial.fill(MatrixXd::Zero(3, kBodyCount));
    tree.CalcRigidBodyFrameSpatialAccelerationsRelativeToWorldExpressedInWorld(
        *tree_context, of_tree, &spatial[0], &spatial[1]);
    loose.CalcRigidBodyFrameSpatialAccelerationsRelativeToWorldExpressedInWorld(
        *loose_context, of_loose, &spatial[2], &spatial[3]);
    const std::string which = ", tree " + std::to_string(seed);
    ExpectNear(spatial[2], spatial[0], 1e-9 * spatial[0].norm(), "angular accelerations" + which);
    ExpectNear(spatial[3], spatial[1], 1e-9 * spatial[1].norm(), "accelerations" + which);

    const auto of_joints =
        tree.CalcJointReactions(*tree_context, tree_loads, {}, {}, *tree_storage);
    const auto reactions = constraints.CalcReactions(*loose_context, workspace.multipliers());
    for (std::size_t i = 0; i < reactions.size(); ++i) {
        ExpectNear(reactions[i].force_in_world_newtons, of_joints[i].force_in_world_newtons, 1e-8,
                   "force of " + reactions[i].constraint_name + which);
        ExpectNear(reactions[i].torque_in_world_newton_metres,
                   of_joints[i].torque_in_world_newton_metres, 1e-8,
                   "torque of " + reactions[i].constraint_name + which);
    }

    // As loads on the free bodies they give the same motion.
    std::vector<AppliedRevoluteJointTorque> torques;
    std::vector<AppliedPrismaticJointForce> forces;
    constraints.AppendAppliedLoads(*loose_context, workspace.multipliers(), loose_loads,
                                   torques, forces);
    VectorXd replayed(velocities.size());
    loose.CalcGeneralizedVelocityDerivatives(*loose_context, loose_loads, torques, forces,
                                             *loose_storage, replayed);
    ExpectNear(replayed, of_loose, 1e-9 * of_loose.norm(), "reactions as loads" + which);
}

// A body that no constraint touches keeps its motion exactly, and makes no difference to the two
// that are joined, also where its velocities lie between theirs.
void CheckBystander() {
    std::array<std::array<VectorXd, 3>, 2> results;
    for (const bool present : {false, true}) {
        RandomNumbers random(5);
        MultibodyModel model;
        std::vector<RigidBodyHandle> joined;
        std::vector<FrameHandle> frames;
        std::optional<RigidBodyHandle> bystander;
        for (const std::string name : {"first", "second"}) {
            joined.push_back(model.AddRigidBody(name, random.Inertia()));
            model.DeclareFreeBody(joined.back());
            frames.push_back(model.AddFixedFrame(name + "_end", joined.back(), random.Pose()));
            if (!present || bystander) continue;
            bystander = model.AddRigidBody("bystander", RandomNumbers(6).Inertia());
            model.DeclareFreeBody(*bystander);
        }
        model.Finalize();
        const MultibodyConstraints constraints(
            model, {FramePairConstraint{"hinge", frames[0], frames[1], {true, true, true},
                                        HeldRotation::kZAxesParallel}});
        ConstraintWorkspace workspace(constraints);
        Expect(constraints.touched_velocity_count() == 12, "a hinge touches the bodies it joins");
        auto context = model.CreateDefaultContext();
        const std::array<CoordinateOwner, 1> follower{joined[1]};
        constraints.AssemblePositions(follower, *context, workspace);
        VectorXd velocities = VectorXd::Ones(model.num_generalized_velocities());
        for (const auto body : joined)
            velocities.segment<6>(model.GetFreeBodyVelocityRange(body).start()) = random.Vector(6);
        model.SetGeneralizedVelocities(context.get(), velocities);
        constraints.CloseVelocities(*context, workspace);
        VectorXd accelerations = velocities;
        constraints.ApplyConstraintForces(*context, workspace, accelerations);
        for (std::size_t i = 0; const auto body : joined) {
            const auto range = model.GetFreeBodyVelocityRange(body);
            results[present][i++] = accelerations.segment(range.start(), range.size());
        }
        results[present][2] = workspace.multipliers();
        if (!bystander) continue;
        const auto range = model.GetFreeBodyVelocityRange(*bystander);
        ExpectNear(context->generalized_velocities().segment(range.start(), range.size()),
                   VectorXd::Ones(6), 0.0, "closing leaves the velocities of others alone");
        ExpectNear(accelerations.segment(range.start(), range.size()), VectorXd::Ones(6), 0.0,
                   "constraint forces leave others alone");
    }
    for (std::size_t i = 0; i < 3; ++i)
        ExpectNear(results[1][i], results[0][i], 1e-12 * results[0][i].norm(),
                   "others make no difference to what is joined");
}

// Between bodies that cannot move a constraint holds nothing, which has to be permitted. The rest
// of the model goes on as it would.
void CheckNothingToHold() {
    RandomNumbers random(4);
    MultibodyModel model;
    const auto wall = model.AddRigidBody("wall", random.Inertia());
    model.AddWeldJoint("weld", model.world_frame(), model.body_frame(wall));
    model.DeclareFreeBody(model.AddRigidBody("ball", random.Inertia()));
    model.Finalize();
    const auto apply = [&](bool permitted) {
        const MultibodyConstraints constraints(
            model, {FramePairConstraint{"fixed", model.world_frame(), model.body_frame(wall),
                                        {true, true, true}, HeldRotation::kEverything, permitted}});
        ConstraintWorkspace workspace(constraints);
        auto context = model.CreateDefaultContext();
        constraints.AssemblePositions({}, *context, workspace);
        const VectorXd free = random.Vector(6);
        VectorXd held = free;
        constraints.ApplyConstraintForces(*context, workspace, held);
        ExpectNear(held, free, 0.0, "a constraint between fixed bodies changes nothing");
    };
    apply(true);
    ExpectThrows<std::invalid_argument>([&] { apply(false); }, std::array{"'fixed along x'"},
                                        "a constraint between fixed bodies needs permission");
}

// Fitting the stated velocities weighs all bodies. One without inertia about its joint is refused,
// though no constraint touches it.
void CheckBystanderWithoutInertia() {
    MultibodyModel model;
    const auto arm = model.AddRigidBody(
        "arm", {1.0, Vector3d::Zero(), Vector3d::Ones(), Vector3d::Zero()});
    const auto needle = model.AddRigidBody(
        "needle", {1.0, Vector3d::Zero(), {1.0, 1.0, 0.0}, Vector3d::Zero()});
    const auto stopped = model.AddRevoluteJoint("stopped", model.world_frame(),
                                                model.body_frame(arm), Vector3d::UnitZ(), 0.0);
    model.AddRevoluteJoint("loose", model.world_frame(), model.body_frame(needle),
                           Vector3d::UnitZ(), 0.0);
    model.Finalize();
    const MultibodyConstraints constraints(
        model, {CoordinateCouplingConstraint{"stop", {{stopped, 1.0}}}});
    ConstraintWorkspace workspace(constraints);
    auto context = model.CreateDefaultContext();
    constraints.AssemblePositions({}, *context, workspace);
    model.SetGeneralizedVelocities(context.get(), VectorXd::Ones(2));
    ExpectThrows<std::runtime_error>(
        [&] { constraints.AssembleVelocities({}, *context, workspace); },
        std::array{"masses differ so much"}, "a start with a body without inertia");
}

// Two bodies of 10 t and 20 t joined by a rod that weighs next to nothing, pushed towards each
// other along it. They move as one, and the rod carries what that takes.
void CheckLightRodBetweenHeavyBodies() {
    MultibodyModel model;
    const std::array masses{1e4, 1e-9, 2e4};
    std::array<RigidBodyHandle, 3> bodies;
    for (std::size_t i = 0; i < 3; ++i) {
        bodies[i] = model.AddRigidBody(
            "body" + std::to_string(i),
            {masses[i], Vector3d::Zero(), {0.3, 0.4, 0.5}, Vector3d::Zero()});
        model.DeclareFreeBody(bodies[i]);
    }
    const auto end_of_rod = [&](const char* name, double x) {
        return model.AddFixedFrame(name, bodies[1], {Matrix3d::Identity(), {x, 0.0, 0.0}});
    };
    const std::array<bool, 3> all{true, true, true};
    const std::vector<Constraint> balls{
        FramePairConstraint{
            "left", model.body_frame(bodies[0]), end_of_rod("left_end", -0.5), all},
        FramePairConstraint{
            "right", end_of_rod("right_end", 0.5), model.body_frame(bodies[2]), all}};
    model.Finalize();
    auto context = model.CreateDefaultContext();
    VectorXd positions = context->generalized_positions();
    for (std::size_t i = 0; i < 3; ++i)
        positions[model.GetFreeBodyPositionRange(bodies[i]).start() + 4] =
            0.5 * static_cast<double>(i);
    model.SetGeneralizedPositions(context.get(), positions);

    const auto push = [&](std::size_t body, double newtons) {
        return AppliedBodyWrench{bodies[body], Vector3d::Zero(), model.world_frame(),
                                 Vector3d::Zero(), {newtons, 0.0, 0.0}};
    };
    VectorXd accelerations(model.num_generalized_velocities());
    auto storage = model.CreateForwardDynamicsWorkspace();
    model.CalcGeneralizedVelocityDerivatives(*context, std::array{push(0, 300.0), push(2, -100.0)},
                                                {}, {}, *storage, accelerations);
    const MultibodyConstraints constraints(model, balls);
    ConstraintWorkspace workspace(constraints);
    constraints.ApplyConstraintForces(*context, workspace, accelerations);
    const double together = 200.0 / 3e4;
    for (const std::size_t i : {0, 2})
        Expect(std::abs(accelerations[model.GetFreeBodyVelocityRange(bodies[i]).start() + 3] -
                        together) < 1e-15,
               "heavy bodies on a light rod move as one");
    const auto reactions = constraints.CalcReactions(*context, workspace.multipliers());
    ExpectNear(reactions.back().force_in_world_newtons,
               Vector3d(2e4 * together + 100.0, 0.0, 0.0), 1e-9, "force in a light rod");
}

// Uniform rods of 1 kg in the plane of x and y, gravity along -y. The crank A-C and the last rod
// B-D turn in the world, the coupler C-D on the crank; a pin closes the loop at D.
struct Linkage {
    MultibodyModel model;
    std::array<JointHandle, 3> joints;  // At A, C and B.
    std::unique_ptr<MultibodyConstraints> constraints;
    std::unique_ptr<ConstraintWorkspace> workspace;
    std::unique_ptr<MultibodyEvaluationContext> context;

    explicit Linkage(double coupler_error = 0.0, double size = 1.0, bool holds_all = false,
                     bool may_be_redundant = false) {
        std::array<RigidBodyHandle, 3> rods;
        for (std::size_t i = 0; i < 3; ++i) {
            const double length = size + (i == 1 ? coupler_error : 0.0);
            const double moment = length * length / 3.0;
            rods[i] = model.AddRigidBody(
                std::array{"crank_rod", "coupler", "last_rod"}[i],
                {1.0, {0.5 * length, 0.0, 0.0}, {1e-3 * moment, moment, moment}, Vector3d::Zero()});
        }
        const auto at = [&](double x) {
            return FixedFramePoseParameters{Matrix3d::Identity(), {x, 0.0, 0.0}};
        };
        const auto b = model.AddFixedFrame("B", WorldFrameOwner{}, at(size));
        const auto c = model.AddFixedFrame("C", rods[0], at(size));
        const Vector3d z = Vector3d::UnitZ();
        joints = {model.AddRevoluteJoint("crank", model.world_frame(), model.body_frame(rods[0]), z,
                                         0.0),
                  model.AddRevoluteJoint("elbow", c, model.body_frame(rods[1]), z, 0.0),
                  model.AddRevoluteJoint("last", b, model.body_frame(rods[2]), z, 0.0)};
        const auto pin = model.AddFixedFrame("pin", rods[1], at(size + coupler_error));
        const auto end = model.AddFixedFrame("end", rods[2], at(size));
        model.SetGravityVector({0.0, -9.81, 0.0});
        model.Finalize();
        constraints = std::make_unique<MultibodyConstraints>(
            model, std::vector<Constraint>{FramePairConstraint{
                       "pin", pin, end, {true, true, holds_all},
                       holds_all ? HeldRotation::kZAxesParallel : HeldRotation::kNothing,
                       may_be_redundant}});
        workspace = std::make_unique<ConstraintWorkspace>(*constraints);
        context = model.CreateDefaultContext();
    }
    // Of the joints at A, C and B, as the model orders them.
    [[nodiscard]] VectorXd Arrange(double crank, double elbow, double last) const {
        VectorXd values(3);
        const std::array stated{crank, elbow, last};
        for (std::size_t i = 0; i < 3; ++i)
            values[model.GetJointVelocityRange(joints[i]).start()] = stated[i];
        return values;
    }
    void Set(double angle, double rate) {
        model.SetGeneralizedState(context.get(), Arrange(angle, -angle, angle),
                                  Arrange(rate, -rate, rate));
    }
};

// A parallelogram: the coupler does not turn, and one equation governs the angle of the others.
void CheckParallelogramAgainstItsEquation() {
    Linkage linkage;
    constexpr double angle = 0.7, rate = 1.9, gravity = 9.81;
    linkage.Set(angle, rate);
    VectorXd accelerations(3);
    auto storage = linkage.model.CreateForwardDynamicsWorkspace();
    linkage.model.CalcGeneralizedVelocityDerivatives(*linkage.context, {}, {}, {}, *storage,
                                                     accelerations);
    linkage.constraints->ApplyConstraintForces(*linkage.context, *linkage.workspace, accelerations);
    const double expected = -2.0 * gravity * std::cos(angle) / (5.0 / 3.0);
    ExpectNear(accelerations, linkage.Arrange(expected, -expected, expected), 1e-12,
               "acceleration of the parallelogram");

    // Of the coupler on the last rod: half of what the coupler takes to rise, and along x what the
    // moments about B leave.
    const double rise = expected * std::cos(angle) - rate * rate * std::sin(angle);
    const double force_y = -0.5 * (rise + gravity);
    const double force_x =
        (std::cos(angle) * (force_y - 0.5 * gravity) - expected / 3.0) / std::sin(angle);
    const auto reactions =
        linkage.constraints->CalcReactions(*linkage.context, linkage.workspace->multipliers());
    ExpectNear(reactions.front().force_in_world_newtons, Vector3d(force_x, force_y, 0.0), 1e-12,
               "force in the pin of the parallelogram");
}

void CheckClosingAgain() {
    Linkage linkage;
    linkage.Set(0.7, 1.9);
    const VectorXd positions = linkage.context->generalized_positions();
    linkage.model.SetGeneralizedPositions(linkage.context.get(),
                                          positions + linkage.Arrange(2e-3, 1e-3, -3e-3));
    linkage.constraints->ClosePositions(*linkage.context, *linkage.workspace);
    ExpectNear(linkage.workspace->position_errors(), VectorXd::Zero(2), 1e-13, "closed again");

    // What is taken out of the velocities has no kinetic energy in common with what may stay.
    const VectorXd stated = linkage.Arrange(1.0, 2.0, -0.5);
    linkage.model.SetGeneralizedVelocities(linkage.context.get(), stated);
    linkage.constraints->CloseVelocities(*linkage.context, *linkage.workspace);
    const VectorXd allowed = linkage.context->generalized_velocities();
    ExpectNear(linkage.workspace->velocity_jacobian() * allowed, VectorXd::Zero(2), 1e-15,
               "velocities allowed again");
    MatrixXd mass(3, 3);
    linkage.model.CalcGeneralizedMassMatrix(*linkage.context, mass);
    ExpectNear((stated - allowed).transpose() * mass * allowed, MatrixXd::Zero(1, 1), 1e-14,
               "the smallest change");
}

void CheckStarts() {
    const auto assemble = [](Linkage& linkage, double angle) {
        linkage.Set(angle, 0.0);
        return linkage.constraints->AssemblePositions({}, *linkage.context, *linkage.workspace);
    };
    Linkage rounded(5e-5);
    const StartCorrection correction = assemble(rounded, 1.0);
    Expect(std::abs(correction.error_before - 5e-5) < 1e-15 &&
               correction.equation_name == "pin along x",
           "what was open is told");
    Expect(std::abs(correction.change) > 1e-6 && std::abs(correction.change) < 1e-4,
           "what was changed is told");
    ExpectNear(rounded.workspace->position_errors(), VectorXd::Zero(2), 1e-13,
               "rounding is closed");

    using Parts = std::array<const char*, 2>;
    const auto expect_refused = [&](Linkage&& linkage, double angle, const Parts& parts,
                                    const char* description) {
        ExpectThrows<std::invalid_argument>([&] { assemble(linkage, angle); }, parts, description);
    };
    expect_refused(Linkage(1e-3), 1.0, {"'pin along x' by 1.00e-03", "Closing would change joint"},
                   "a millimetre is not rounding");
    expect_refused(Linkage(5e-5, 0.01), 1.0,
                   {"'pin along x' by 5.00e-05", "Closing would change joint"},
                   "a small gap that turns a small linkage far is not rounding");
    expect_refused(Linkage(1e-3, 50.0), 1.0,
                   {"'pin along x' by 1.00e-03", "Closing would change joint"},
                   "a millimetre between long rods is not rounding, though it hardly turns them");
    expect_refused(Linkage(2.5), 1.0, {"by 2.50e+00", "no closed position was found"},
                   "a coupler that does not reach is told");
    expect_refused(Linkage(0.0, 1.0, true), 1.0, {"'pin along z', 'pin about x', 'pin about y'",
                                                  "say no more"},
                   "a pin holds what the joints ensure already");
    expect_refused(Linkage(), 0.0, {"'pin along", "singular position"},
                   "a start at a singular position");

    // One rod, and the abscissa of its end held: this says the less, the nearer the rod lies to the
    // x axis. What decides is where the rod is once its end is held, not where it was stated to be.
    const auto assemble_rod = [](double stated_angle, double held_angle, bool follows = false) {
        MultibodyModel model;
        const double length = 0.7, moment = length * length / 3.0;
        const Vector3d along(length, 0.0, 0.0);
        const auto rod = model.AddRigidBody(
            "rod", {1.0, 0.5 * along, {1e-3 * moment, moment, moment}, Vector3d::Zero()});
        const std::array<CoordinateOwner, 1> joint{model.AddRevoluteJoint(
            "turn", model.world_frame(), model.body_frame(rod), Vector3d::UnitZ(), 0.0)};
        const auto end = model.AddFixedFrame("end", rod, {Matrix3d::Identity(), along});
        const auto held_at = model.AddFixedFrame(
            "held_at", WorldFrameOwner{},
            {Matrix3d::Identity(), {length * std::cos(held_angle), 0.0, 0.0}});
        model.Finalize();
        const MultibodyConstraints constraints(
            model, {FramePairConstraint{"abscissa", held_at, end, {true, false, false},
                                        HeldRotation::kNothing}});
        ConstraintWorkspace workspace(constraints);
        const auto context = model.CreateDefaultContext();
        model.SetGeneralizedState(context.get(), VectorXd::Constant(1, stated_angle),
                                  VectorXd::Zero(1));
        constraints.AssemblePositions(follows ? joint : std::span<const CoordinateOwner>{},
                                      *context, workspace);
        return context->generalized_positions()[0];
    };
    assemble_rod(0.00096, 0.00104);
    ExpectThrows<std::invalid_argument>([&] { assemble_rod(0.00104, 0.00096); },
                                        Parts{"'abscissa along x'", "say no more"},
                                        "a start is judged where it closes");

    // The crank is stated, the others follow.
    Linkage moving;
    moving.Set(1.0, 0.0);
    moving.model.SetGeneralizedVelocities(moving.context.get(), moving.Arrange(2.0, 0.0, 0.0));
    const std::array<CoordinateOwner, 2> followers{moving.joints[1], moving.joints[2]};
    moving.constraints->AssembleVelocities(followers, *moving.context, *moving.workspace);
    ExpectNear(moving.context->generalized_velocities(), moving.Arrange(2.0, -2.0, 2.0), 1e-14,
               "the others follow the crank");
    // Where all may follow, the change that takes the least kinetic energy is made.
    const VectorXd stated = moving.Arrange(2.0, 0.5, -0.3);
    moving.model.SetGeneralizedVelocities(moving.context.get(), stated);
    moving.constraints->CloseVelocities(*moving.context, *moving.workspace);
    const VectorXd closest = moving.context->generalized_velocities();
    moving.model.SetGeneralizedVelocities(moving.context.get(), stated);
    const std::vector<CoordinateOwner> everyone(moving.joints.begin(), moving.joints.end());
    moving.constraints->AssembleVelocities(everyone, *moving.context, *moving.workspace);
    ExpectNear(moving.context->generalized_velocities(), closest, 1e-14, "all follow");
    moving.model.SetGeneralizedVelocities(moving.context.get(), moving.Arrange(2.0, 0.0, 0.0));
    ExpectThrows<std::invalid_argument>(
        [&] {
            moving.constraints->AssembleVelocities({}, *moving.context, *moving.workspace);
        },
        Parts{"contradict 'pin along", "joint 'crank'"}, "a crank cannot turn alone");

    // Positions likewise. The crank stays as stated and the others go as far as a coupler takes
    // them that is longer by a fifth: D is where the circles about B and C meet, on the side it
    // was stated on.
    const auto follow = [](Linkage& linkage, std::initializer_list<std::size_t> following) {
        linkage.Set(1.0, 0.0);
        std::vector<CoordinateOwner> owners;
        for (const std::size_t joint : following) owners.emplace_back(linkage.joints[joint]);
        return linkage.constraints->AssemblePositions(owners, *linkage.context, *linkage.workspace);
    };
    Linkage longer(0.2);
    follow(longer, {1, 2});
    const Eigen::Vector2d c(std::cos(1.0), std::sin(1.0)), b(1.0, 0.0);
    const double between = (b - c).norm();
    const double last = std::atan2(b.y() - c.y(), b.x() - c.x()) +
                        std::acos((1.2 * 1.2 - 1.0 - between * between) / (2.0 * between));
    const Eigen::Vector2d d = b + Eigen::Vector2d(std::cos(last), std::sin(last));
    ExpectNear(longer.context->generalized_positions(),
               longer.Arrange(1.0, std::atan2(d.y() - c.y(), d.x() - c.x()) - 1.0, last), 1e-13,
               "the others follow to where the longer coupler closes");
    Expect(longer.context->generalized_positions()[longer.model.GetJointPositionRange(
               longer.joints[0]).start()] == 1.0,
           "what does not follow stays as stated to the last digit");
    // Next to where its end turns back, the rod is sent far past where it closes, and is more open
    // than it was stated for five steps on the way back.
    Expect(std::abs(assemble_rod(1e-4, 0.005, true) - 0.005) < 1e-12,
           "a follower that overshoots comes back to where it closes");
    // What the followers leave open is for all to close, and has to be rounding.
    Linkage rounded_alone(5e-5);
    follow(rounded_alone, {1});
    ExpectNear(rounded_alone.workspace->position_errors(), VectorXd::Zero(2), 1e-13,
               "rounding that a follower cannot close is closed by all");
    Linkage alone(1e-3), too_long(1.0), far_too_long(2.5);
    ExpectThrows<std::invalid_argument>(
        [&] { follow(alone, {1}); },
        Parts{"the followers reach leave open 'pin along", "One way to close from there would"},
        "one follower does not close two equations");
    // With the last rod stretched out from C the coupler passes its end by 2 - (|BC| + 1), which is
    // 0.041. The crank would have to give way.
    ExpectThrows<std::invalid_argument>(
        [&] { follow(too_long, {1, 2}); },
        Parts{"the followers reach leave open 'pin along x' by 4.11e-02",
              "would change joint 'crank'"},
        "a coupler that the followers cannot bring to the last rod is told");
    ExpectThrows<std::invalid_argument>(
        [&] { follow(far_too_long, {0, 1, 2}); },
        Parts{"the followers reach leave open 'pin along x' by 5.0",
              "no closed position was found"},
        "a coupler that reaches past everything is told");
}

// Bodies that slide in the world, each along its own direction, with the origins of some pairs held
// together along an axis in the plane of x and y. They weigh 1 kg, but the third one 9 kg.
struct Sliders {
    struct Held {
        std::size_t first, second;
        double angle_from_x;
    };
    MultibodyModel model;
    std::vector<JointHandle> joints;
    std::unique_ptr<MultibodyConstraints> constraints;
    std::unique_ptr<MultibodyEvaluationContext> context;

    Sliders(const std::vector<Vector3d>& directions, const std::vector<Held>& held) {
        std::vector<RigidBodyHandle> bodies;
        for (std::size_t i = 0; i < directions.size(); ++i) {
            const std::string name = "slider" + std::to_string(i);
            bodies.push_back(model.AddRigidBody(
                name,
                {i == 2 ? 9.0 : 1.0, Vector3d::Zero(), {0.1, 0.1, 0.1}, Vector3d::Zero()}));
            joints.push_back(model.AddPrismaticJoint(name, model.world_frame(),
                                                     model.body_frame(bodies.back()), directions[i],
                                                     0.0));
        }
        std::vector<Constraint> pairs;
        for (const auto& [first, second, angle] : held) {
            const std::string name = "pair" + std::to_string(pairs.size());
            const Eigen::AngleAxisd turn(angle, Vector3d::UnitZ());
            const auto frame = model.AddFixedFrame(name, bodies[first],
                                                   {turn.toRotationMatrix(), Vector3d::Zero()});
            pairs.push_back(FramePairConstraint{
                name, frame, model.body_frame(bodies[second]), {true, false, false}});
        }
        model.Finalize();
        constraints = std::make_unique<MultibodyConstraints>(model, pairs);
        context = model.CreateDefaultContext();
    }
    VectorXd Assemble(const VectorXd& velocities, const std::vector<std::size_t>& followers) {
        model.SetGeneralizedVelocities(context.get(), velocities);
        ConstraintWorkspace workspace(*constraints);
        std::vector<CoordinateOwner> owners;
        for (const std::size_t follower : followers) owners.emplace_back(joints[follower]);
        constraints->AssembleVelocities(owners, *context, workspace);
        return context->generalized_velocities();
    }
};

void CheckFollowers() {
    // Three that move as one, the last of which follows. Which pairs say so makes no difference:
    // the others meet halfway.
    const Vector3d x = Vector3d::UnitX(), y = Vector3d::UnitY();
    for (const std::size_t beside : {0, 2}) {
        Sliders three({x, x, x}, {{0, 2, 0.0}, {1, beside, 0.0}});
        ExpectNear(three.Assemble(Vector3d(0.0018, 0.0, 0.0), {2}), Vector3d::Constant(0.0009),
                   1e-15, "others give way before a follower does");
    }
    // Only at a hundred million metres per second could the follower make up for the other one.
    ExpectThrows<std::invalid_argument>(
        [&] { Sliders({x, y}, {{0, 1, 1e-8}}).Assemble(Eigen::Vector2d(1.0, 0.0), {1}); },
        std::array{"contradict 'pair0 along x'", "joint 'slider0'"}, "a follower does not run off");
    // The first and the third move as one, and with them the second, a million times slower.
    Sliders geared({x, y, x}, {{0, 2, 0.0}, {0, 1, 0.5 * std::numbers::pi - 1e-6}});
    const VectorXd fitted = geared.Assemble(Vector3d(1.0, 0.0, 0.0), {0, 2});
    ExpectNear(fitted, Vector3d(0.1, 1e-7, 0.1), 1e-9, "followers share by their masses");
    Expect(std::abs(fitted.y() - std::tan(1e-6) * fitted.x()) < 1e-15, "every equation is met");
}

// x = 0.5 + 0.25 theta. A torque of 8 N m accelerates the pinion and the rack together.
// Referring both inertias to the pinion gives I = 0.75 + 4 * 0.25^2 = 1 kg m^2.
void CheckRackAndPinion() {
    MultibodyModel model;
    const auto pinion = model.AddRigidBody(
        "pinion", {1.0, Vector3d::Zero(), {0.5, 0.5, 0.75}, Vector3d::Zero()});
    const auto rack = model.AddRigidBody(
        "rack", {4.0, Vector3d::Zero(), {0.1, 0.1, 0.1}, Vector3d::Zero()});
    const auto shaft = model.AddRevoluteJoint(
        "shaft", model.world_frame(), model.body_frame(pinion), Vector3d::UnitZ(), 0.0);
    const auto slide = model.AddPrismaticJoint(
        "slide", model.world_frame(), model.body_frame(rack), Vector3d::UnitX(), 0.0);
    model.Finalize();
    const int angle = model.GetJointPositionRange(shaft).start();
    const int x = model.GetJointPositionRange(slide).start();
    const int spin = model.GetJointVelocityRange(shaft).start();
    const int speed = model.GetJointVelocityRange(slide).start();
    auto context = model.CreateDefaultContext();
    for (const double scale : {1.0, -1e-140, 1e160}) {
        const MultibodyConstraints mesh(model, {CoordinateCouplingConstraint{
            "mesh", {{shaft, -0.25 * scale}, {slide, scale}}, 0.5 * scale}});
        ConstraintWorkspace workspace(mesh);
        VectorXd q(2), v(2);
        q[angle] = 10.0;
        q[x] = 3.00012;
        v[spin] = 4.0;
        v[speed] = 0.0;
        model.SetGeneralizedState(context.get(), q, v);
        ExpectThrows<StartOffConstraints>(
            [&] { mesh.AssemblePositions({}, *context, workspace); },
            std::array{"mesh", "1.20e-04"}, "start gap in metres whatever the scale");
        q[x] = 3.00008;
        model.SetGeneralizedPositions(context.get(), q);
        mesh.AssemblePositions({}, *context, workspace);
        q[x] = 0.5;
        model.SetGeneralizedPositions(context.get(), q);
        const std::array<CoordinateOwner, 1> follows{slide};
        mesh.AssemblePositions(follows, *context, workspace);
        mesh.AssembleVelocities(follows, *context, workspace);
        q[x] = 3.0;
        v[speed] = 1.0;
        ExpectNear(context->generalized_positions(), q, 1e-13, "the angle counts full turns");
        ExpectNear(context->generalized_velocities(), v, 1e-14, "rack follows pinion speed");
        VectorXd acceleration = VectorXd::Zero(2);
        acceleration[spin] = 8.0 / 0.75;
        mesh.ApplyConstraintForces(*context, workspace, acceleration);
        Expect(std::abs(acceleration[spin] - 8.0) < 1e-13 &&
                   std::abs(acceleration[speed] - 2.0) < 1e-13,
               "rack and pinion share the inertia");
        const auto loads = mesh.CalcCouplingLoads(workspace.multipliers());
        if (loads.size() != 2 ||
            !std::holds_alternative<AppliedRevoluteJointTorque>(loads[0].load) ||
            !std::holds_alternative<AppliedPrismaticJointForce>(loads[1].load)) {
            Expect(false, "pinion torque and rack force must both be reported in term order");
            continue;
        }
        const auto torque = std::get<AppliedRevoluteJointTorque>(loads[0].load);
        const auto force = std::get<AppliedPrismaticJointForce>(loads[1].load);
        Expect(torque.joint == shaft && force.joint == slide &&
                   std::abs(torque.torque_newton_metres + 2.0) < 1e-13 &&
                   std::abs(force.force_newtons - 8.0) < 1e-13 &&
                   std::abs(workspace.multipliers()[0] - 8.0) < 1e-13,
               "normalized multiplier, torque and force in term order");
        Expect(mesh.CalcReactions(*context, workspace.multipliers()).empty(),
               "a coupling has no spatial reaction");
        // A step of ten radians is harmless for constant rows. Its end still needs closing.
        VectorXd start = VectorXd::Zero(2);
        start[x] = 0.5;
        q[x] += 0.001;
        v[speed] += 0.01;
        model.SetGeneralizedState(context.get(), q, v);
        mesh.CloseStateReachedFrom(start, *context, workspace);
        const auto& end = context->generalized_positions();
        const auto& rates = context->generalized_velocities();
        Expect(std::abs(end[x] - 0.25 * end[angle] - 0.5) < 1e-14 &&
                   std::abs(rates[speed] - 0.25 * rates[spin]) < 1e-14,
               "close both position and speed after a long turn");
        Expect(!mesh.DescribeSingularPosition(*context, workspace), "constant rank");
    }

    // Equal magnitudes: divide by the first coefficient (-2). A unit torque
    // accelerates both coordinates at 1/(0.75+4), with -4/(0.75+4) on the shaft.
    const MultibodyConstraints tied(
        model, {CoordinateCouplingConstraint{"tie", {{shaft, -2.0}, {slide, 2.0}}, 0.0}});
    ConstraintWorkspace work(tied);
    context = model.CreateDefaultContext();
    tied.RequireIndependentEquations(*context, work);
    VectorXd acceleration = VectorXd::Zero(2);
    acceleration[spin] = 1.0 / 0.75;
    tied.ApplyConstraintForces(*context, work, acceleration);
    Expect(std::abs(work.multipliers()[0] + 4.0 / 4.75) < 1e-14,
           "first coefficient fixes the sign of the normalized multiplier on a tie");
}

// Two spatial constraints hold the free body's origin at (1,0,0). Between and after them
// come two couplings, both of which load the same slide.
void CheckMixedLoads() {
    MultibodyModel model;
    const RigidBodyInertiaParameters inertia{1.0, Vector3d::Zero(), Vector3d::Ones(),
                                            Vector3d::Zero()};
    const auto body = model.AddRigidBody("float", inertia);
    model.DeclareFreeBody(body);
    const auto wheel = model.AddRigidBody("wheel", inertia);
    const auto slider = model.AddRigidBody("slider", inertia);
    const auto carriage = model.AddRigidBody("carriage", inertia);
    const auto world = model.world_frame();
    // With a free parent, the shaft has different position and velocity indices.
    const auto shaft = model.AddRevoluteJoint(
        "shaft", model.body_frame(body), model.body_frame(wheel), Vector3d::UnitZ(), 0.0);
    const auto slide = model.AddPrismaticJoint(
        "slide", world, model.body_frame(slider), Vector3d::UnitX(), 0.0);
    const auto travel = model.AddPrismaticJoint(
        "travel", world, model.body_frame(carriage), Vector3d::UnitX(), 0.0);
    model.Finalize();
    ExpectThrows<std::invalid_argument>(
        [&] { MultibodyConstraints(model, {CoordinateCouplingConstraint{
                  "range", {{slide, 1e200}, {travel, 1e-200}}, 0.0}}); },
        std::array{"range", "travel"}, "normalization must not erase a term");
    auto context = model.CreateDefaultContext();
    VectorXd q = context->generalized_positions();
    const int x = model.GetFreeBodyPositionRange(body).start() + 4;
    q[x] = 1.0;
    q[model.GetJointPositionRange(shaft).start()] = 3.0;
    q[model.GetJointPositionRange(slide).start()] = 2.0;
    q[model.GetJointPositionRange(travel).start()] = 1.0;
    const auto frame = model.body_frame(body);
    const MultibodyConstraints mixed(
        model, {FramePairConstraint{"guide", world, frame, {false, true, true}},
                CoordinateCouplingConstraint{
                    "mesh", {{shaft, -2.0}, {slide, 1.0}, {travel, -0.5}}, -4.5},
                DistanceConstraint{"rod", world, frame, 1.0},
                CoordinateCouplingConstraint{"stop", {{slide, 0.5}}, 1.0}});
    ConstraintWorkspace workspace(mixed);
    model.SetGeneralizedPositions(context.get(), q);
    mixed.RequireIndependentEquations(*context, workspace);
    ExpectNear(workspace.position_errors(), VectorXd::Zero(5), 0.0, "mixed equations");
    const VectorXd multipliers = (VectorXd(5) << 2.0, 3.0, 4.0, 5.0, 7.0).finished();
    const auto spatial = mixed.CalcReactions(*context, multipliers);
    Expect(spatial.size() == 2 && spatial[0].constraint_name == "guide" &&
               spatial[1].constraint_name == "rod" &&
               spatial[0].force_in_world_newtons == Vector3d(0.0, 2.0, 3.0) &&
               spatial[1].force_in_world_newtons == Vector3d(5.0, 0.0, 0.0),
           "spatial reactions skip coupling rows");
    const auto loads = mixed.CalcCouplingLoads(multipliers);
    Expect(loads.size() == 4 && loads[0].constraint_name == "mesh" &&
               loads[1].constraint_name == "mesh" && loads[2].constraint_name == "mesh" &&
               loads[3].constraint_name == "stop" &&
               std::holds_alternative<AppliedRevoluteJointTorque>(loads[0].load) &&
               std::holds_alternative<AppliedPrismaticJointForce>(loads[1].load) &&
               std::holds_alternative<AppliedPrismaticJointForce>(loads[2].load) &&
               std::holds_alternative<AppliedPrismaticJointForce>(loads[3].load) &&
               std::get<AppliedRevoluteJointTorque>(loads[0].load).torque_newton_metres == 4.0 &&
               std::get<AppliedPrismaticJointForce>(loads[1].load).force_newtons == -2.0 &&
               std::get<AppliedPrismaticJointForce>(loads[2].load).force_newtons == 1.0 &&
               std::get<AppliedPrismaticJointForce>(loads[3].load).force_newtons == 7.0,
           "individual contributions to the same joint");
    std::vector<AppliedBodyWrench> wrenches;
    std::vector<AppliedRevoluteJointTorque> torques;
    std::vector<AppliedPrismaticJointForce> forces;
    mixed.AppendAppliedLoads(*context, multipliers, wrenches, torques, forces);
    VectorXd applied(model.num_generalized_velocities());
    model.CalcBodyWrenchAppliedGeneralizedForces(*context, wrenches, applied);
    for (const auto& torque : torques)
        applied[model.GetJointVelocityRange(torque.joint).start()] += torque.torque_newton_metres;
    for (const auto& force : forces)
        applied[model.GetJointVelocityRange(force.joint).start()] += force.force_newtons;
    ExpectNear(applied, workspace.velocity_jacobian().transpose() * multipliers, 0.0,
               "mixed virtual work");

    // The other closed position is across the point where the rod loses its direction.
    VectorXd across = q;
    across[x] = -1.0;
    model.SetGeneralizedPositions(context.get(), across);
    ExpectThrows<ConstraintFailure>(
        [&] { mixed.CloseStateReachedFrom(q, *context, workspace); },
        std::array{"rod", "coincide"}, "mixed rows still check the path");
}

// Coaxial rotors have absolute angles a and a + b. Their mean angle is held at zero.
// In the speed metric a'^2 + (a' + b')^2 + x'^2 the row a + b/2 has norm 1/sqrt(2).
// After scaling it has norm one. At x = 0 the other row, x cos(a), is orthogonal
// to it, so the weakest direction relative to the start measures exactly |cos(a)|.
void CheckCouplingScale() {
    MultibodyModel model;
    const auto first = model.AddRigidBody("first", RandomNumbers(1).Inertia());
    const auto second = model.AddRigidBody("second", RandomNumbers(2).Inertia());
    const auto slider = model.AddRigidBody("slider", RandomNumbers(3).Inertia());
    const auto axis = Vector3d::UnitZ();
    const auto a = model.AddRevoluteJoint(
        "a", model.world_frame(), model.body_frame(first), axis, 0.0);
    const auto b = model.AddRevoluteJoint(
        "b", model.body_frame(first), model.body_frame(second), axis, 0.0);
    model.AddPrismaticJoint("slide", model.world_frame(), model.body_frame(slider),
                            Vector3d::UnitX(), 0.0);
    model.Finalize();
    const auto at = [&](double cosine) {
        VectorXd q = VectorXd::Zero(3);
        q[model.GetJointPositionRange(a).start()] = std::acos(cosine);
        q[model.GetJointPositionRange(b).start()] = -2.0 * std::acos(cosine);
        return q;
    };
    for (const double scale : {1.0, -1e-100, 1e100}) {
        const MultibodyConstraints constraints(
            model, {CoordinateCouplingConstraint{"rotors", {{a, scale}, {b, scale / 2}}, 0.0},
                    FramePairConstraint{"guide", model.body_frame(first), model.body_frame(slider),
                                        {true, false, false}}});
        auto context = model.CreateDefaultContext();
        ConstraintWorkspace workspace(constraints);
        constraints.RequireIndependentEquations(*context, workspace);
        for (const double cosine : {0.012, 0.008}) {
            model.SetGeneralizedPositions(context.get(), at(cosine));
            const auto reason = constraints.DescribeSingularPosition(*context, workspace);
            Expect(cosine < 0.01 ? reason && reason->contains("guide") : !reason,
                   "a coupling's scale preserves the singularity threshold");
        }
        model.SetGeneralizedPositions(context.get(), at(0.0008));
        ExpectThrows<ConstraintFailure>(
            [&] { constraints.CloseStateReachedFrom(at(0.0015), *context, workspace); },
            std::array{"step ends next to"}, "the same threshold at a step end");
    }
}

void CheckCouplingDeclarations() {
    MultibodyModel model;
    const auto a = model.AddRigidBody("a", RandomNumbers(1).Inertia());
    const auto b = model.AddRigidBody("b", RandomNumbers(2).Inertia());
    const auto x = model.AddPrismaticJoint(
        "slide", model.world_frame(), model.body_frame(a), Vector3d::UnitX(), 0.0);
    const auto ball = model.AddBallRpyJoint(
        "ball", model.world_frame(), model.body_frame(b), Vector3d::Zero());
    model.Finalize();
    const auto reject = [&](std::vector<CoordinateCouplingTerm> terms, double constant,
                            const char* reason) {
        ExpectThrows<std::invalid_argument>(
            [&] { MultibodyConstraints(model, {CoordinateCouplingConstraint{
                      "invalid", terms, constant}}); },
            std::array{"invalid", reason}, reason);
    };
    reject({}, 0.0, "nonzero");
    reject({{x, 0.0}}, 0.0, "nonzero");
    reject({{x, 1.0}, {x, 0.0}}, 0.0, "'slide' more than once");
    reject({{ball, 1.0}}, 0.0, "'ball'");
    reject({{x, std::numeric_limits<double>::infinity()}}, 0.0, "finite coefficient");
    reject({{x, 1e-200}}, 1e200, "constant");
    reject({{x, 1e200}}, 1e-200, "constant");
    reject({{{}, 1.0}}, 0.0, "term 1");

    const CoordinateCouplingConstraint lock{"stop", {{x, -4.0}}, -1.0};
    const MultibodyConstraints fixed(model, {lock});
    ConstraintWorkspace workspace(fixed);
    auto context = model.CreateDefaultContext();
    fixed.AssemblePositions(std::array<CoordinateOwner, 1>{x}, *context, workspace);
    Expect(context->generalized_positions()[model.GetJointPositionRange(x).start()] == 0.25,
           "one term holds a joint fixed");
    const MultibodyConstraints twice(model, {lock, lock});
    ConstraintWorkspace repeated(twice);
    ExpectThrows<std::invalid_argument>(
        [&] { twice.RequireIndependentEquations(*context, repeated); },
        std::array{"stop", "say no more"}, "constant rows still have to be independent");
}

// The angles of a ball joint are what was stated, not the turn that they make together: pitched by
// 1.5 rad, roll and yaw all but cancel each other.
void CheckStatedAnglesOfBallJoint() {
    MultibodyModel model;
    const auto body = model.AddRigidBody("body", RandomNumbers(1).Inertia());
    model.AddBallRpyJoint("ball", model.world_frame(), model.body_frame(body), Vector3d::Zero());
    const auto place = model.AddFixedFrame(
        "place", WorldFrameOwner{},
        {Eigen::AngleAxisd(1.5, Vector3d::UnitY()).toRotationMatrix(), Vector3d::Zero()});
    model.Finalize();
    auto context = model.CreateDefaultContext();
    model.SetGeneralizedPositions(context.get(), Vector3d(7e-4, 1.5, 7e-4));
    const MultibodyConstraints constraints(
        model, {FramePairConstraint{"held", place, model.body_frame(body), {},
                                    HeldRotation::kEverything}});
    ConstraintWorkspace workspace(constraints);
    ExpectThrows<std::invalid_argument>(
        [&] { constraints.AssemblePositions({}, *context, workspace); },
        std::array{"Closing would change joint 'ball' about", "by -7.00e-04"},
        "stated angles are not changed without asking");
}

void CheckDistance() {
    MultibodyModel model;
    const auto first = model.AddRigidBody("horizontal", RandomNumbers(1).Inertia());
    const auto second = model.AddRigidBody("vertical", RandomNumbers(2).Inertia());
    const auto a = model.body_frame(first);
    const auto b = model.body_frame(second);
    const auto x = model.AddPrismaticJoint("x", model.world_frame(), a, Vector3d::UnitX(), 0.0);
    const auto z = model.AddPrismaticJoint("z", model.world_frame(), b, Vector3d::UnitZ(), 0.0);
    model.Finalize();
    const auto at = [&](double horizontal, double vertical) {
        VectorXd position(2);
        position[model.GetJointPositionRange(x).start()] = horizontal;
        position[model.GetJointPositionRange(z).start()] = vertical;
        return position;
    };
    ExpectThrows<std::invalid_argument>(
        [&] { MultibodyConstraints(model, {DistanceConstraint{"same", a, a, 1.0}}); },
        std::array{"same", "one body"}, "a distance needs two bodies");
    ExpectThrows<std::invalid_argument>(
        [&] { MultibodyConstraints(model, {DistanceConstraint{"short", a, b, 0.0}}); },
        std::array{"short", "positive"}, "a distance must be positive");
    const MultibodyConstraints link(model, {DistanceConstraint{"link", a, b, 1.0}});
    auto context = model.CreateDefaultContext();
    ConstraintWorkspace workspace(link);
    const std::array<CoordinateOwner, 1> follows{z};
    ExpectThrows<StartOffConstraints>(
        [&] { link.AssemblePositions(follows, *context, workspace); },
        std::array{"link", "coincide"}, "no initial direction");
    ExpectThrows<ConstraintFailure>([&] { link.CalcEquations(*context, workspace); },
                                    std::array{"link", "coincide"}, "no trial direction");
    model.SetGeneralizedPositions(context.get(), at(0.8, 0.4));
    link.AssemblePositions(follows, *context, workspace);
    ExpectNear(context->generalized_positions(), at(0.8, 0.6), 1e-13, "one end follows");

    // Neither body turns. The longer chord turns the line through more than a right angle.
    const auto step = [&](double horizontal, double vertical) {
        model.SetGeneralizedPositions(context.get(), at(horizontal, vertical));
        link.CloseStateReachedFrom(at(1.0, 0.0), *context, workspace);
    };
    step(0.8, 0.6);
    ExpectThrows<ConstraintFailure>([&] { step(-0.28, 0.96); }, std::array{"line of action"},
                                    "a long step with no body turning");

    // A follower goes from 0.1 to -0.05 m to meet two other sliders and stay 0.05 m from
    // the origin. Its first step, limited to 0.1 m, lands on that origin. Half the step works.
    const auto along = Vector3d::UnitX();
    Sliders three({along, along, along}, {});
    const auto moving = three.model.GetFrameByName("slider0");
    const MultibodyConstraints together(
        three.model, {DistanceConstraint{"short", three.model.world_frame(), moving, 0.05},
                      FramePairConstraint{"left", moving, three.model.GetFrameByName("slider1"),
                                          {true, false, false}},
                      FramePairConstraint{"right", moving, three.model.GetFrameByName("slider2"),
                                          {true, false, false}}});
    ConstraintWorkspace fitting(together);
    const std::array<CoordinateOwner, 1> follower{three.joints.front()};
    three.model.SetGeneralizedPositions(three.context.get(), Vector3d(0.1, -0.05, -0.05));
    try {
        together.AssemblePositions(follower, *three.context, fitting);
    } catch (const StartOffConstraints& failure) {
        Expect(false, std::string("a trial coincidence should lead to a shorter step: ") +
                          failure.what());
        return;
    }
    ExpectNear(three.context->generalized_positions(), Vector3d::Constant(-0.05), 1e-13,
               "coincidence at a trial position only");
}

void CheckDistanceHeldPoints() {
    // The arm turns about z. The slider moves along z, setting the scale of relative speed
    // to one. Only the arm changes the distance along x. Its speed is measured at its own tip,
    // giving 0.002 / sqrt(2.000004) > 1e-3. Measuring it at the slider would instead give
    // 0.002 / sqrt(10.000004) < 1e-3 and make the answer depend on which end was named first.
    MultibodyModel model;
    const auto arm = model.AddRigidBody("arm", RandomNumbers(1).Inertia());
    const auto slider = model.AddRigidBody("slider", RandomNumbers(2).Inertia());
    const auto tip = model.AddFixedFrame("tip", arm, {Matrix3d::Identity(), {1.0, 0.002, 0.0}});
    const auto guide = model.AddFixedFrame("guide", WorldFrameOwner{},
                                           {Matrix3d::Identity(), {3.0, 0.002, 0.0}});
    const auto carriage = model.body_frame(slider);
    model.AddRevoluteJoint("turn", model.world_frame(), model.body_frame(arm),
                           Vector3d::UnitZ(), 0.0);
    model.AddPrismaticJoint("slide", guide, carriage, Vector3d::UnitZ(), 0.0);
    model.Finalize();
    const auto context = model.CreateDefaultContext();
    for (const auto& link : {DistanceConstraint{"tip first", tip, carriage, 2.0},
                             DistanceConstraint{"slider first", carriage, tip, 2.0}}) {
        const MultibodyConstraints constraints(model, {link});
        ConstraintWorkspace workspace(constraints);
        try {
            constraints.RequireIndependentEquations(*context, workspace);
        } catch (const std::invalid_argument& failure) {
            Expect(false, link.name + ": measure each end at its own origin. " + failure.what());
        }
    }
}

void CheckTurningLine() {
    // A short link holds the tip of a metre arm near the world origin. With the turn and
    // translation interpolated separately the tip travels well outside the chord. Its directions
    // at the two interior samples change more abruptly than the chord estimate allows for.
    MultibodyModel model;
    const auto body = model.AddRigidBody("arm", RandomNumbers(1).Inertia());
    model.DeclareFreeBody(body);
    const auto tip = model.AddFixedFrame("tip", body, {Matrix3d::Identity(), Vector3d::UnitX()});
    model.Finalize();
    auto context = model.CreateDefaultContext();
    constexpr double length = 1e-4;
    const MultibodyConstraints link(
        model, {DistanceConstraint{"short", model.world_frame(), tip, length}});
    ConstraintWorkspace workspace(link);
    const auto at = [&](double side) {
        const Eigen::Quaterniond turn(Eigen::AngleAxisd(side * 0.1, Vector3d::UnitZ()));
        const Vector3d direction(std::cos(0.88), side * std::sin(0.88), 0.0);
        VectorXd positions(7);
        positions << turn.w(), turn.vec(), length * direction - turn * Vector3d::UnitX();
        return positions;
    };
    const auto start = at(-1.0);
    model.SetGeneralizedPositions(context.get(), start);
    link.RequireIndependentEquations(*context, workspace);
    model.SetGeneralizedPositions(context.get(), at(1.0));
    ExpectThrows<ConstraintFailure>(
        [&] { link.CloseStateReachedFrom(start, *context, workspace); },
        std::array{"line of action"}, "a curved path that the chord alone would admit");
}

void CheckAngularScaleAndHeldPoint() {
    // Only the small z component of the second axis changes the angle at this universal joint.
    // With the first end fixed, scaling by the point speed would halve its measured effect.
    // With both ends turning, the first has a 2 m arm and the second none, giving squared speeds
    // (5, 1). Measuring at the first origin would instead give (1, 5) and reject this joint too.
    for (bool fixed : {true, false}) {
        MultibodyModel model;
        const auto second = model.AddRigidBody("second", RandomNumbers(2).Inertia());
        const auto at = FixedFramePoseParameters{Matrix3d::Identity(), {0.0, 2.0, 0.0}};
        const auto origin = model.body_frame(second);
        auto first = model.world_frame();
        if (!fixed) {
            first = model.body_frame(model.AddRigidBody("first", RandomNumbers(1).Inertia()));
            model.AddRevoluteJoint("first_turn", model.world_frame(), first,
                                   Vector3d::UnitX(), 0.0);
        }
        const auto pivot = fixed ? model.world_frame()
                                 : model.AddFixedFrame("pivot", WorldFrameOwner{}, at);
        model.AddRevoluteJoint("second_turn", pivot, origin,
                               Vector3d(1.0, 0.0, 0.0015).normalized(), 0.0);
        const auto end = fixed ? model.AddFixedFrame("end", second, at) : origin;
        model.Finalize();
        const MultibodyConstraints joint(
            model, {FramePairConstraint{"held", first, end, {},
                                        HeldRotation::kFirstXPerpendicularToSecondY}});
        ConstraintWorkspace workspace(joint);
        try {
            joint.RequireIndependentEquations(*model.CreateDefaultContext(), workspace);
        } catch (const std::invalid_argument& failure) {
            const std::string what =
                fixed ? "scale by angular motion" : "hold at the second origin";
            Expect(false, what + ": " + failure.what());
        }
    }
}

void CheckRepetitions() {
    MultibodyModel model;
    const auto slide = [&](const std::string& name, const Vector3d& axis) {
        const auto body = model.AddRigidBody(
            name, {1.0, Vector3d::Zero(), Vector3d::Ones(), Vector3d::Zero()});
        return model.AddPrismaticJoint(name + "_joint", model.world_frame(),
                                       model.body_frame(body), axis, 0.0);
    };
    const auto first = slide("first", Vector3d::UnitX());
    const auto second = slide("second", Vector3d::UnitY());
    const auto anchor = model.AddFixedFrame("anchor", WorldFrameOwner{},
                                            {Matrix3d::Identity(), {-1, -1, 0}});
    model.Finalize();
    auto context = model.CreateDefaultContext();
    const auto index = model.GetJointVelocityRange(first).start();
    const auto frame = model.body_frame(model.GetRigidBodyByName("first"));
    const CoordinateCouplingConstraint lock{"lock", {{first, 1}}, 0, true};
    auto copy = lock;
    copy.name = "copy";
    const auto reject = [&](CoordinateCouplingConstraint other, const char* why) {
        MultibodyConstraints constraints(model, {lock, other});
        ConstraintWorkspace workspace(constraints);
        ExpectThrows<std::invalid_argument>(
            [&] { constraints.AssemblePositions({}, *context, workspace); }, std::array{why},
            "refuse an unpermitted, inconsistent or almost dependent pair");
    };
    copy.may_be_redundant = false;
    reject(copy, "copy");
    copy.may_be_redundant = true;
    copy.terms.push_back({second, 1e-9});
    reject(copy, "nearly repeated");
    copy.terms.pop_back();
    copy.constant = 1e-5;
    reject(copy, "leave open");
    copy.constant = 0;
    model.SetGeneralizedPositions(context.get(), VectorXd::Zero(2));

    // More equations than velocities, no remaining motion. The third row is independent
    // and needs no permission. Two copies share the load equally.
    const CoordinateCouplingConstraint stop{"stop", {{second, 1}}, 0};
    for (const int copies : {1, 2}) {
        std::vector<Constraint> stated{lock, stop};
        if (copies == 2) stated.push_back(copy);
        MultibodyConstraints constraints(model, stated);
        ConstraintWorkspace workspace(constraints);
        constraints.AssemblePositions({}, *context, workspace);
        const auto here = constraints.ExamineIndependence(*context, workspace);
        Expect(here.independent_count == 2 && here.idle_multipliers.cols() == copies - 1 &&
                   here.idle_shares[1] < 1e-13,
               "only the repeated lock needs permission");
        VectorXd acceleration = VectorXd::Constant(2, 4);
        constraints.ApplyConstraintForces(*context, workspace, acceleration);
        Expect(acceleration.norm() < 1e-13 &&
                   std::abs(workspace.multipliers()[0] + 4.0 / copies) < 1e-13,
               "one and two locks produce the same acceleration and total load");
    }

    // S = diag(1, 1, 1/sqrt(2)). For unit loads, minimizing ||S^-1 lambda|| gives
    // -1/2 on all three rows, whereas minimizing ||lambda|| gives -2/3 on the sum.
    const MultibodyConstraints sum(
        model, {lock, CoordinateCouplingConstraint{"other", {{second, 1}}, 0, true},
                CoordinateCouplingConstraint{"sum", {{first, 1}, {second, 1}}, 0, true}});
    ConstraintWorkspace sharing(sum);
    sum.AssemblePositions({}, *context, sharing);
    VectorXd load = VectorXd::Ones(2);
    sum.ApplyConstraintForces(*context, sharing, load);
    ExpectNear(sharing.multipliers(), Vector3d::Constant(-0.5), 1e-13,
               "share the load in the scaled equations");

    // Numerical dependence is not exact: x = 0 and x + 1e-12 y = 0 pass the rank test.
    // At y' = 10 the retained combination leaves rates of +/-5e-12, with zero biases.
    const MultibodyConstraints close(
        model, {lock, CoordinateCouplingConstraint{"almost", {{first, 1}, {second, 1e-12}},
                                                   0, true}});
    ConstraintWorkspace similar(close);
    close.AssemblePositions({}, *context, similar);
    VectorXd fast = VectorXd::Zero(2);
    fast[model.GetJointVelocityRange(second).start()] = 10.0;
    model.SetGeneralizedVelocities(context.get(), fast);
    ExpectThrows<StartOffConstraints>(
        [&] { close.AssembleVelocities({}, *context, similar); }, std::array{"velocities", "lock"},
        "the fitted velocity must satisfy both original equations");
    model.SetGeneralizedVelocities(context.get(), fast);
    ExpectThrows<ConstraintFailure>(
        [&] { close.CloseVelocities(*context, similar); }, std::array{"velocities", "lock"},
        "the step-end velocity must satisfy both original equations");
    model.SetGeneralizedVelocities(context.get(), VectorXd::Zero(2));

    // The largest contributions alone would name only the two permitted rows.
    const MultibodyConstraints mixed(
        model, {stop, CoordinateCouplingConstraint{"along", {{first, 1}}, 0, true},
                CoordinateCouplingConstraint{"across", {{first, 1}, {second, 1e-6}}, 0, true}});
    ConstraintWorkspace mixed_start(mixed);
    ExpectThrows<std::invalid_argument>(
        [&] { mixed.AssemblePositions({}, *context, mixed_start); },
        std::array{"stop", "permission"}, "a small unpermitted contribution still counts");

    // The same coordinate also held by an oblique link. At x=0 the two rows always
    // coincide up to scale, but the link's transverse speed contributes vx^2/(2 sqrt(2)).
    const DistanceConstraint link{"link", anchor, frame, std::sqrt(2.0), true};
    MultibodyConstraints both(model, {lock, link});
    ConstraintWorkspace work(both);
    both.AssemblePositions({}, *context, work);
    VectorXd speed = VectorXd::Zero(2);
    speed[index] = 1;
    model.SetGeneralizedVelocities(context.get(), speed);
    VectorXd trial = VectorXd::Zero(2);
    both.ApplyConstraintForces(*context, work, trial);
    Expect(std::abs(work.acceleration_biases()[1] - std::sqrt(2.0) / 4) < 1e-14,
           "trial velocity alone can make accelerations incompatible");
    both.CloseVelocities(*context, work);
    Expect(context->generalized_velocities().norm() < 1e-14,
           "the fitted velocity admits accelerations");

    // Repetition must not turn a very weak follower into one that takes all the motion.
    for (const int copies : {1, 2, 8}) {
        const CoordinateCouplingConstraint weak{"gear", {{first, 1}, {second, 8e-7}}, 0, true};
        MultibodyConstraints gear(model, std::vector<Constraint>(copies, weak));
        ConstraintWorkspace workspace(gear);
        gear.AssemblePositions({}, *context, workspace);
        model.SetGeneralizedVelocities(context.get(), 1e-4 * speed);
        gear.AssembleVelocities(std::array<CoordinateOwner, 1>{second}, *context, workspace);
        Expect(context->generalized_velocities().norm() < 1e-13,
               "weak follower stays still however often the equation is stated");
    }

    // A slide along x already holds y. Its declared reaction is wholly undetermined.
    MultibodyConstraints guide(model, {FramePairConstraint{
        "guide", model.world_frame(), frame, {false, true, false}, HeldRotation::kNothing, true}});
    ConstraintWorkspace workspace(guide);
    guide.AssemblePositions({}, *context, workspace);
    guide.AssembleVelocities({}, *context, workspace);
    const auto here = guide.ExamineIndependence(*context, workspace);
    Expect(here.independent_count == 0 && here.idle_shares[0] == 1.0,
           "the joint already guarantees every equation");
    VectorXd acceleration = speed;
    guide.ApplyConstraintForces(*context, workspace, acceleration);
    ExpectNear(acceleration, speed, 1e-15, "no extra loads when nothing is left to hold");
    model.SetGeneralizedPositions(context.get(), speed);
    guide.CloseStateReachedFrom(VectorXd::Zero(2), *context, workspace);
}

// A rotating pair of axes holds a slide at zero. The two rows of its Jacobian vary as
// (cos(angle), -sin(angle)), so both the free multiplier and the load sharing must turn.
void CheckChangingRepetition() {
    MultibodyModel model;
    const RigidBodyInertiaParameters unit{1.0, Vector3d::Zero(), Vector3d::Ones(),
                                         Vector3d::Zero()};
    const auto table = model.AddRigidBody("table", unit);
    const auto slider = model.AddRigidBody("slider", unit);
    const auto turn = model.AddRevoluteJoint("turn", model.world_frame(), model.body_frame(table),
                                              Vector3d::UnitZ(), 0.0);
    const auto slide = model.AddPrismaticJoint("slide", model.world_frame(),
                                               model.body_frame(slider), Vector3d::UnitX(), 0.0);
    const Eigen::AngleAxisd tilt(std::acos(1e-9), Vector3d::UnitX());
    const auto tilted =
        model.AddFixedFrame("tilted", table, {tilt.toRotationMatrix(), Vector3d::Zero()});
    model.Finalize();
    const MultibodyConstraints guide(
        model, {FramePairConstraint{"stop", model.body_frame(table), model.body_frame(slider),
                                    {true, true, false}, HeldRotation::kNothing, true}});
    ConstraintWorkspace workspace(guide);
    auto context = model.CreateDefaultContext();
    guide.AssemblePositions({}, *context, workspace);
    const int spin = model.GetJointVelocityRange(turn).start();
    const int speed = model.GetJointVelocityRange(slide).start();
    VectorXd velocities = VectorXd::Zero(2);
    velocities[spin] = 2.0;
    // With a metre of opening the two singular values at this trial position are both one.
    VectorXd open = VectorXd::Zero(2);
    open[model.GetJointPositionRange(slide).start()] = 1.0;
    model.SetGeneralizedPositions(context.get(), open);
    VectorXd trial = VectorXd::Zero(2);
    ExpectThrows<ConstraintFailure>(
        [&] { guide.ApplyConstraintForces(*context, workspace, trial); },
        std::array{"stop along", "independent directions"},
        "the trial position gives no clear choice of directions");
    model.SetGeneralizedPositions(context.get(), VectorXd::Zero(2));

    // At zero a separate lock on x would not take part in the y projection at all.
    // Nearby it would, so permission on the projection alone must not suffice.
    const auto split = [&](FrameHandle axes) {
        return MultibodyConstraints(
            model, {CoordinateCouplingConstraint{"required", {{slide, 1}}, 0},
                    FramePairConstraint{"across", axes, model.body_frame(slider),
                                        {false, true, false}, HeldRotation::kNothing, true}});
    };
    const auto partial = split(model.body_frame(table));
    ConstraintWorkspace probe(partial);
    ExpectThrows<std::invalid_argument>(
        [&] { partial.AssemblePositions({}, *context, probe); },
        std::array{"required", "permission"}, "permission is needed at nearby positions too");
    // The share of the lock is about 1e-9 |sin(angle)|. It stays below 1e-10 in the
    // starting probes, then exceeds it on a step that otherwise passes the path checks.
    const auto later = split(tilted);
    ConstraintWorkspace permitted_start(later);
    later.AssemblePositions({}, *context, permitted_start);
    VectorXd turned = VectorXd::Zero(2);
    turned[model.GetJointPositionRange(turn).start()] = 0.4;
    model.SetGeneralizedPositions(context.get(), turned);
    ExpectThrows<ConstraintFailure>(
        [&] { later.CloseStateReachedFrom(VectorXd::Zero(2), *context, permitted_start); },
        std::array{"required", "permission"}, "permission must still hold at the step end");
    model.SetGeneralizedPositions(context.get(), VectorXd::Zero(2));

    for (int i = 0; i <= 6; ++i) {
        const double angle = i * std::numbers::pi / 12.0;
        const VectorXd previous = context->generalized_positions();
        VectorXd positions = previous;
        positions[model.GetJointPositionRange(turn).start()] = angle;
        model.SetGeneralizedState(context.get(), positions, velocities);
        guide.CloseStateReachedFrom(previous, *context, workspace);
        const auto here = guide.ExamineIndependence(*context, workspace);
        ExpectNear(here.idle_shares, Eigen::Vector2d(std::sin(angle), std::cos(angle)), 1e-13,
                   "the idle direction follows the table");
        VectorXd acceleration = VectorXd::Zero(2);
        acceleration[speed] = 1.0;
        guide.ApplyConstraintForces(*context, workspace, acceleration);
        ExpectNear(workspace.multipliers(), Eigen::Vector2d(-std::cos(angle), std::sin(angle)),
                   1e-13, "the table always transmits the same force");
    }
}

void CheckPermittedPin() {
    Linkage pin(0.0, 1.0, true, true);
    pin.Set(0.0, 0.0);
    ExpectThrows<std::invalid_argument>(
        [&] { pin.constraints->AssemblePositions({}, *pin.context, *pin.workspace); },
        std::array{"multibody constraints: ", "pin along x", "Start away", "singular position"},
        "permission cannot admit a flattened four-bar");
    pin.Set(1.0, 1.0);
    pin.constraints->AssemblePositions({}, *pin.context, *pin.workspace);
    const auto step = [&](double from, double to) {
        pin.Set(from, 1.0);
        const VectorXd previous = pin.context->generalized_positions();
        pin.Set(to, 1.0);
        pin.constraints->CloseStateReachedFrom(previous, *pin.context, *pin.workspace);
    };
    step(0.7, 0.65);
    Expect(!pin.constraints->DescribeSingularPosition(*pin.context, *pin.workspace),
           "permanently idle directions do not signal a singular position");
    ExpectThrows<ConstraintFailure>([&] { step(0.02, 1e-5); }, std::array{"next to"},
                                    "a loss of one more direction at the step end");
    Expect(pin.constraints->DescribeSingularPosition(*pin.context, *pin.workspace).has_value(),
           "the weakest retained direction names the approaching singularity");
    ExpectThrows<ConstraintFailure>([&] { step(0.02, -0.03); }, std::array{"may pass"},
                                    "a loss of one more direction inside a step");

    Linkage required, allowed(0.0, 1.0, false, true);
    const auto loads = [](Linkage& linkage) {
        linkage.Set(0.7, 1.0);
        auto& work = *linkage.workspace;
        linkage.constraints->AssemblePositions({}, *linkage.context, work);
        VectorXd acceleration = linkage.Arrange(2.0, -1.0, 4.0);
        linkage.constraints->ApplyConstraintForces(*linkage.context, work, acceleration);
        return work.multipliers();
    };
    ExpectNear(loads(required), loads(allowed), 0.0, "permission alone changes no loads");
}

void CheckRectangularBricard() {
    // On this branch alternate angles t and s obey (1 + sin t)(1 + sin s) = 1.
    // Give the same motion to every cut without using a projection as the reference.
    std::array<MatrixXd, 3> reference;
    for (std::size_t cut = 0; cut < 6; ++cut) {
        tests::RectangularBricard loop(cut);
        auto& model = loop.model;
        auto context = model.CreateDefaultContext();
        auto unpermitted = loop.closure;
        unpermitted.may_be_redundant = false;
        MultibodyConstraints strict(model, {unpermitted});
        ConstraintWorkspace rejected(strict);
        ExpectThrows<std::invalid_argument>(
            [&] { strict.RequireIndependentEquations(*context, rejected); },
            std::array{"say no more"}, "Bricard needs permission");
        MultibodyConstraints constraints(model, {loop.closure});
        ConstraintWorkspace workspace(constraints);
        constraints.AssemblePositions({}, *context, workspace);
        auto storage = model.CreateForwardDynamicsWorkspace();
        VectorXd positions(5), velocities(5);
        const auto set = [&](double angle, double rate) {
            const double factor = 1.0 + std::sin(angle);
            const double other = std::asin(-std::sin(angle) / factor);
            const double other_rate = -rate * std::cos(angle) / (factor * factor * std::cos(other));
            for (std::size_t i = 0; i < loop.pins.size(); ++i) {
                if (i == cut) continue;
                const auto pin = loop.pins[i];
                positions[model.GetJointPositionRange(pin).start()] = i % 2 ? other : angle;
                velocities[model.GetJointVelocityRange(pin).start()] = i % 2 ? other_rate : rate;
            }
            model.SetGeneralizedState(context.get(), positions, velocities);
        };
        if (cut == 1) {
            // From the rectangular position the turn estimate (0.318) lies between
            // the limits from the weakest retained direction (0.204) and the strongest (0.571).
            set(0.8, 0.0);
            ExpectThrows<ConstraintFailure>(
                [&] { constraints.CloseStateReachedFrom(VectorXd::Zero(5), *context, workspace); },
                std::array{"turns a body"}, "Bricard: limit the step by the weakest direction");
        }
        const std::array angles{0.0, 0.6685, -0.3};
        for (std::size_t pose = 0; pose < angles.size(); ++pose) {
            set(angles[pose], pose == 0 ? 0.0 : 1.25);
            const auto here = constraints.ExamineIndependence(*context, workspace);
            Expect(here.independent_count == 4 && here.idle_multipliers.cols() == 1,
                   "Bricard: four independent equations");
            const auto& rows = workspace.velocity_jacobian();
            Expect(workspace.position_errors().norm() < 1e-13 &&
                       (rows * velocities).norm() < 1e-13,
                   "Bricard: prescribed closed position and tangent");
            Expect((rows.transpose() * here.idle_multipliers).norm() < 1e-13,
                   "Bricard: changing the multiplier along the null space adds no load");
            VectorXd acceleration(5);
            model.CalcGeneralizedVelocityDerivatives(*context, {}, {}, {}, *storage, acceleration);
            constraints.ApplyConstraintForces(*context, workspace, acceleration);
            Expect((rows * acceleration + workspace.acceleration_biases()).norm() < 1e-12,
                   "Bricard: accelerations meet all five equations");
            MatrixXd angular(3, 5), origin(3, 5);
            model.CalcRigidBodyFrameSpatialAccelerationsRelativeToWorldExpressedInWorld(
                *context, acceleration, &angular, &origin);
            MatrixXd spatial(6, 5);
            spatial << angular, origin;
            if (cut == 0)
                reference[pose] = spatial;
            else
                ExpectNear(spatial, reference[pose], 1e-11, "Bricard: all six cuts agree");
            // Unit alternating pin rates give dP2/dt = (-1,0,-1), reflected inertia
            // 4.50 + 0.51 kg m^2 and gravitational torque 9.81 N m at release.
            if (pose == 0)
                ExpectNear(origin.col(2), (327.0 / 167.0) * Vector3d(-1, 0, -1), 1e-12,
                           "Bricard: acceleration of P2 at release");
            // A zero bias can be a combination of large, cancelling terms at speed.
            model.SetGeneralizedVelocities(context.get(), 400.0 * velocities);
            constraints.CloseVelocities(*context, workspace);
            ExpectNear(context->generalized_velocities(), 400.0 * velocities, 1e-10,
                       "Bricard: fast tangent motion is compatible");

            // Several open coordinates together give the unprojected Jacobian an apparent
            // fifth direction. Correcting along it can exceed the 1e-4 allowance.
            positions += 1e-5 * Eigen::Vector<double, 5>(-1.25, 1.25, 0.32, -0.21, 1.19);
            model.SetGeneralizedPositions(context.get(), positions);
            constraints.AssemblePositions({}, *context, workspace);
            constraints.CalcEquations(*context, workspace);
            Expect(workspace.position_errors().norm() < 3e-13,
                   "Bricard: close an open loop before settling the count");
        }
    }
}

void CheckSingularPositions() {
    Linkage linkage;
    linkage.Set(1.0, 0.0);
    linkage.constraints->RequireIndependentEquations(*linkage.context, *linkage.workspace);
    const auto describe_at = [&](double angle) {
        linkage.Set(angle, 1.0);
        return linkage.constraints->DescribeSingularPosition(*linkage.context, *linkage.workspace);
    };
    const auto step = [&](double from, double to) {
        linkage.Set(from, 1.0);
        const Eigen::VectorXd start = linkage.context->generalized_positions();
        linkage.Set(to, 1.0);
        linkage.constraints->CloseStateReachedFrom(start, *linkage.context, *linkage.workspace);
    };
    Expect(!describe_at(0.05), "well clear of the singular position");
    Expect(describe_at(1e-3).value_or("").contains("'pin along"),
           "near the singular position");
    step(0.04, 0.02);
    ExpectThrows<ConstraintFailure>([&] { step(0.04, 1e-4); }, std::array{"next to a singular"},
                                    "no step ends too close to the singular position");
    ExpectThrows<ConstraintFailure>([&] { step(0.02, -0.03); },
                                    std::array{"may pass a singular position"},
                                    "no step passes the singular position");
    ExpectThrows<ConstraintFailure>([&] { step(0.3, 0.3 + 2.0 * std::numbers::pi); },
                                    std::array{"turns a body too far"},
                                    "no step goes all the way round");
    linkage.Set(std::numbers::pi, 1.0);  // Whose sine is not quite zero.
    VectorXd accelerations = VectorXd::Zero(3);
    ExpectThrows<ConstraintFailure>(
        [&] {
            linkage.constraints->ApplyConstraintForces(*linkage.context, *linkage.workspace,
                                                       accelerations);
        },
        std::array{"says no more"}, "no forces are found at the singular position");

    // A table turns under a slider that it holds in one of its planes. With the slider at rest the
    // equation changes with the slide alone, as 0.975 - cos(angle): this is zero at 0.224 rad.
    // Between -0.24 rad and zero that lies in the half next to -0.24 rad, and the equation at zero
    // differs from the one in the middle by 0.4 of it only.
    MultibodyModel model;
    const RigidBodyInertiaParameters inertia{1.0, Vector3d::Zero(), {1.0, 1.0, 1.0},
                                             Vector3d::Zero()};
    const auto table = model.AddRigidBody("table", inertia);
    const auto slider = model.AddRigidBody("slider", inertia);
    const Vector3d along = Vector3d(-1.0, 0.0, 0.975).normalized();
    const auto turn = model.AddRevoluteJoint("turn", model.world_frame(), model.body_frame(table),
                                             Vector3d::UnitZ(), 0.0);
    const auto slide = model.AddPrismaticJoint("slide", model.world_frame(),
                                               model.body_frame(slider), along, 0.0);
    Matrix3d plane;
    plane.col(0) = Vector3d(1.0, 0.0, 1.0).normalized();
    plane.col(1) = Vector3d::UnitY();
    plane.col(2) = plane.col(0).cross(plane.col(1));
    const auto on_table = model.AddFixedFrame("on_table", table, {plane, Vector3d::Zero()});
    const auto on_slider = model.AddFixedFrame("on_slider", slider, {Matrix3d::Identity(), -along});
    model.Finalize();
    const MultibodyConstraints constraints(
        model, {FramePairConstraint{"held", on_table, on_slider, {true, false, false},
                                    HeldRotation::kNothing}});
    ConstraintWorkspace workspace(constraints);
    const auto context = model.CreateDefaultContext();
    const auto table_at = [&](double angle) {
        VectorXd positions(2);
        positions[model.GetJointPositionRange(turn).start()] = angle;
        positions[model.GetJointPositionRange(slide).start()] = 1.0;
        return positions;
    };
    const auto turn_table = [&](double from, double to) {
        model.SetGeneralizedState(context.get(), table_at(to), VectorXd::Zero(2));
        constraints.CloseStateReachedFrom(table_at(from), *context, workspace);
    };
    model.SetGeneralizedState(context.get(), table_at(0.0), VectorXd::Zero(2));
    constraints.RequireIndependentEquations(*context, workspace);
    turn_table(-0.1, 0.0);
    ExpectThrows<ConstraintFailure>([&] { turn_table(-0.24, 0.0); },
                                    std::array{"may pass a singular position"},
                                    "no step passes a singular position in its first half");
    ExpectThrows<ConstraintFailure>([&] { turn_table(0.0, -0.24); },
                                    std::array{"may pass a singular position"},
                                    "nor in its second half");
}

}  // namespace

int main() {
    CheckWhatIsHeld();
    CheckRatesOfEveryHeldDirection();
    for (const unsigned seed : {1, 2, 3, 4, 5}) CheckJointsRestatedAsConstraints(seed);
    CheckBystander();
    CheckNothingToHold();
    CheckBystanderWithoutInertia();
    CheckLightRodBetweenHeavyBodies();
    CheckParallelogramAgainstItsEquation();
    CheckClosingAgain();
    CheckStarts();
    CheckFollowers();
    CheckRackAndPinion();
    CheckMixedLoads();
    CheckCouplingScale();
    CheckCouplingDeclarations();
    CheckStatedAnglesOfBallJoint();
    CheckDistance();
    CheckDistanceHeldPoints();
    CheckTurningLine();
    CheckAngularScaleAndHeldPoint();
    CheckRepetitions();
    CheckChangingRepetition();
    CheckPermittedPin();
    CheckRectangularBricard();
    CheckSingularPositions();
    if (failure_count != 0) return 1;
    std::printf("PASS multibody constraints\n");
    return 0;
}
